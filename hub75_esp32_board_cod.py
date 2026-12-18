#include <Arduino.h>
#include <ESP32-HUB75-MatrixPanel-I2S-DMA.h>
#include <math.h>

// --- PANEL MÉRET BEÁLLÍTÁSA ---
#define PANEL_RES_X 64
#define PANEL_RES_Y 64
#define PANEL_CHAIN 1

// --- HUB75 LÁBKIOSZTÁS ---
#define R1_PIN 25
#define G1_PIN 26
#define B1_PIN 27
#define R2_PIN 14
#define G2_PIN 12
#define B2_PIN 13
#define A_PIN 23
#define B_PIN 19
#define C_PIN 5
#define D_PIN 17
#define E_PIN 21
#define LAT_PIN 4
#define OE_PIN 15
#define CLK_PIN 16

// --- 6 DB HALL-49E SZENZOR LÁBKIOSZTÁSA ---
#define NUM_SENSORS 6
#define MAX_MAGNETS 2

const int SENSOR_PINS[NUM_SENSORS] = {
    34, // 0: (10, 10)
    35, // 1: (25, 10)
    36, // 2: (10, 25)
    39, // 3: (25, 25)
    33, // 4: (10, 40)
    32  // 5: (25, 40)
};

// --- SZENZOROK PIXELKOORDINÁTÁI (X, Y) ---
const float NODE_X[NUM_SENSORS] = {10.0f, 25.0f, 10.0f, 25.0f, 10.0f, 25.0f};
const float NODE_Y[NUM_SENSORS] = {10.0f, 10.0f, 25.0f, 25.0f, 40.0f, 40.0f};

// --- BELSŐ ZÓNÁRA HANGOLT SZŰRÉSI ÉS INTERPOLÁCIÓS PARAMÉTEREK ---
const float WEAK_DEADZONE =
    4.0f; // Alacsony, hogy középen mind a 4 szenzor beleszóljon
const float WEAK_DETECT_THRESHOLD = 14.0f; // Egy szenzoros minimum
const float WEAK_CLUSTER_SUM =
    16.0f; // 4 szenzor összege középen -> nem tűnik el a jel!
const float WEAK_MAX_DELTA = 140.0f;

const float STRONG_THRESHOLD = 220.0f; // Ennyi felett "Erős mágnes"
const float STRONG_MAX_DELTA = 800.0f;

const float INTERP_RADIUS =
    24.0f; // Átlós szomszéd (21.2 px) is biztosan benne van
const float STRONG_EXCLUSION_RADIUS = 23.0f;
const float WEIGHT_POWER =
    1.0f; // Lineáris súlyozás -> szépen behúzza középre a pontot!

const float EMA_ALPHA = 0.25f;
const float POS_SMOOTH = 0.28f;
const float STRENGTH_SMOOTH = 0.22f;

// --- ÁRAMLÁSI ÉS SÁV PARAMÉTEREK ---
const float BAND_HALF_WIDTH = 2.5f;
const float FLOW_SPEED = 0.28f;
const float WAVE_FREQ = 0.45f;
float flowPhase = 0.0f;
float idleLogoAlpha = 1.0f;

// --- ÁLLAPOTVÁLTOZÓK ---
float baseline[NUM_SENSORS] = {0};
float filteredAdc[NUM_SENSORS] = {0};
float currentDelta[NUM_SENSORS] = {0};

struct TrackedMagnet {
  bool active = false;
  bool isStrong = false;
  float x = 0.0f;
  float y = 0.0f;
  float strength = 0.0f;
};

TrackedMagnet magnets[MAX_MAGNETS];
unsigned long lastDebugMs = 0;

uint16_t frameBuffer[PANEL_RES_Y][PANEL_RES_X];
MatrixPanel_I2S_DMA *dma_display = nullptr;

// --- 5x7-es BITMAP BETŰK AZ "ERICSSON" FELIRATHOZ ---
const uint8_t GLYPH_E[7] = {0b11111, 0b10000, 0b10000, 0b11110,
                            0b10000, 0b10000, 0b11111};
const uint8_t GLYPH_R[7] = {0b11110, 0b10001, 0b10001, 0b11110,
                            0b10100, 0b10010, 0b10001};
const uint8_t GLYPH_I[7] = {0b01100, 0b01100, 0b01100, 0b01100,
                            0b01100, 0b01100, 0b01100};
const uint8_t GLYPH_C[7] = {0b01110, 0b10001, 0b10000, 0b10000,
                            0b10000, 0b10001, 0b01110};
const uint8_t GLYPH_S[7] = {0b01111, 0b10000, 0b10000, 0b01110,
                            0b00001, 0b00001, 0b11110};
const uint8_t GLYPH_O[7] = {0b01110, 0b10001, 0b10001, 0b10001,
                            0b10001, 0b10001, 0b01110};
const uint8_t GLYPH_N[7] = {0b10001, 0b11001, 0b10101, 0b10101,
                            0b10011, 0b10001, 0b10001};

const uint8_t *ERICSSON_WORD[8] = {GLYPH_E, GLYPH_R, GLYPH_I, GLYPH_C,
                                   GLYPH_S, GLYPH_S, GLYPH_O, GLYPH_N};

// HSV -> RGB a szivárványos felirathoz
void hsvToRgb(uint8_t h, uint8_t s, uint8_t v, uint8_t &r, uint8_t &g,
              uint8_t &b) {
  uint8_t region = h / 43;
  uint8_t remainder = (h - (region * 43)) * 6;

  uint8_t p = (v * (255 - s)) >> 8;
  uint8_t q = (v * (255 - ((s * remainder) >> 8))) >> 8;
  uint8_t t = (v * (255 - ((s * (255 - remainder)) >> 8))) >> 8;

  switch (region) {
  case 0:
    r = v;
    g = t;
    b = p;
    break;
  case 1:
    r = q;
    g = v;
    b = p;
    break;
  case 2:
    r = p;
    g = v;
    b = t;
    break;
  case 3:
    r = p;
    g = q;
    b = v;
    break;
  case 4:
    r = t;
    g = p;
    b = v;
    break;
  default:
    r = v;
    g = p;
    b = q;
    break;
  }
}

float dist2D(float x1, float y1, float x2, float y2) {
  float dx = x1 - x2;
  float dy = y1 - y2;
  return sqrtf(dx * dx + dy * dy);
}

float distToSegment(float px, float py, float x1, float y1, float x2, float y2,
                    float &outT) {
  float dx = x2 - x1;
  float dy = y2 - y1;
  float lenSq = dx * dx + dy * dy;
  float t = ((px - x1) * dx + (py - y1) * dy) / lenSq;
  t = constrain(t, 0.0f, 1.0f);
  outT = t;
  float projX = x1 + t * dx;
  float projY = y1 + t * dy;
  return dist2D(px, py, projX, projY);
}

void blendPixel(int x, int y, uint8_t r, uint8_t g, uint8_t b) {
  if (x < 0 || x >= PANEL_RES_X || y < 0 || y >= PANEL_RES_Y)
    return;

  uint16_t oldCol = frameBuffer[y][x];
  uint8_t oldR = ((oldCol >> 11) & 0x1F) << 3;
  uint8_t oldG = ((oldCol >> 5) & 0x3F) << 2;
  uint8_t oldB = (oldCol & 0x1F) << 3;

  frameBuffer[y][x] =
      dma_display->color565(max(oldR, r), max(oldG, g), max(oldB, b));
}

// --- DINAMIKUS ERICSSON LOGÓ (KÉK SÁVOK + SZIVÁRVÁNYOS "ERICSSON" FELIRAT) ---
void drawEricssonLogo(float alpha, float phase) {
  const float cx = 31.5f;
  const float cy = 24.0f;
  const float halfDx = 12.0f;
  const float halfDy = -4.8f;
  const float barRadius = 3.0f;
  const float barSpacing = 11.0f;

  float breathe = 0.80f + 0.20f * sinf(phase * 0.25f);

  // 1. Három döntött, lekerekített sáv
  for (int b = -1; b <= 1; b++) {
    float barCy = cy + b * barSpacing;
    float x1 = cx - halfDx;
    float y1 = barCy - halfDy;
    float x2 = cx + halfDx;
    float y2 = barCy + halfDy;

    int minX = max(0, (int)floorf(min(x1, x2) - barRadius - 1.0f));
    int maxX = min(PANEL_RES_X - 1, (int)ceilf(max(x1, x2) + barRadius + 1.0f));
    int minY = max(0, (int)floorf(min(y1, y2) - barRadius - 1.0f));
    int maxY = min(PANEL_RES_Y - 1, (int)ceilf(max(y1, y2) + barRadius + 1.0f));

    for (int py = minY; py <= maxY; py++) {
      for (int px = minX; px <= maxX; px++) {
        float t = 0.0f;
        float d = distToSegment((float)px, (float)py, x1, y1, x2, y2, t);

        if (d <= barRadius + 0.8f) {
          float edge = constrain((barRadius + 0.8f - d) / 1.2f, 0.0f, 1.0f);
          float wave = 0.5f + 0.5f * sinf(t * 5.0f - phase * 0.65f + b * 0.7f);
          float sheen = powf(wave, 3.0f);
          float intensity = alpha * edge * breathe;

          uint8_t r = (uint8_t)(intensity * (10.0f + sheen * 150.0f));
          uint8_t g = (uint8_t)(intensity * (90.0f + sheen * 165.0f));
          uint8_t bCol = (uint8_t)(intensity * (220.0f + sheen * 35.0f));
          blendPixel(px, py, r, g, bCol);
        }
      }
    }
  }

  // 2. "ERICSSON" felirat alul - lágyan áramló SZIVÁRVÁNYOS színekkel
  const int startX = 5;
  const int startY = 51;
  const int charStep = 7;

  for (int c = 0; c < 8; c++) {
    const uint8_t *glyph = ERICSSON_WORD[c];
    int gx = startX + c * charStep;

    for (int row = 0; row < 7; row++) {
      uint8_t bits = glyph[row];
      for (int col = 0; col < 5; col++) {
        if (bits & (1 << (4 - col))) {
          int px = gx + col;
          int py = startY + row;

          // Folyamatosan úszó szivárvány színátmenet a betűkön
          uint8_t hue = ((uint8_t)(px * 4) - (uint8_t)(phase * 14.0f)) & 0xFF;
          uint8_t r, g, bCol;
          hsvToRgb(hue, 235, (uint8_t)(230.0f * alpha * breathe), r, g, bCol);
          blendPixel(px, py, r, g, bCol);
        }
      }
    }
  }
}

void drawFlowingBand(float x1, float y1, float x2, float y2, float intensity,
                     float phase) {
  float dx = x2 - x1;
  float dy = y2 - y1;
  float len = sqrtf(dx * dx + dy * dy);
  if (len < 1.0f)
    return;

  int minX = max(0, (int)floorf(min(x1, x2) - 4.0f));
  int maxX = min(PANEL_RES_X - 1, (int)ceilf(max(x1, x2) + 4.0f));
  int minY = max(0, (int)floorf(min(y1, y2) - 4.0f));
  int maxY = min(PANEL_RES_Y - 1, (int)ceilf(max(y1, y2) + 4.0f));

  for (int py = minY; py <= maxY; py++) {
    for (int px = minX; px <= maxX; px++) {
      float apx = (float)px - x1;
      float apy = (float)py - y1;

      float t = (apx * dx + apy * dy) / (len * len);
      if (t < 0.0f || t > 1.0f)
        continue;

      float projX = x1 + t * dx;
      float projY = y1 + t * dy;
      float dist = dist2D((float)px, (float)py, projX, projY);

      if (dist <= BAND_HALF_WIDTH) {
        float distAlong = t * len;
        float edgeProfile = 1.0f - (dist / (BAND_HALF_WIDTH + 0.5f));
        float wave = 0.5f + 0.5f * sinf(distAlong * WAVE_FREQ - phase);
        float pulse = powf(wave, 2.2f);
        float totalBright = intensity * edgeProfile * (0.28f + 0.72f * pulse);

        uint8_t r = (uint8_t)(totalBright * pulse * 180.0f);
        uint8_t g = (uint8_t)(totalBright * 210.0f);
        uint8_t b = (uint8_t)(totalBright * 255.0f);

        blendPixel(px, py, r, g, b);
      }
    }
  }
}

void drawActiveNode(float cx, float cy, float intensity, float phase,
                    bool isStrong) {
  float pulseRadius = 4.2f + 0.8f * sinf(phase * 0.6f);
  int minX = max(0, (int)floorf(cx - pulseRadius));
  int maxX = min(PANEL_RES_X - 1, (int)ceilf(cx + pulseRadius));
  int minY = max(0, (int)floorf(cy - pulseRadius));
  int maxY = min(PANEL_RES_Y - 1, (int)ceilf(cy + pulseRadius));

  for (int py = minY; py <= maxY; py++) {
    for (int px = minX; px <= maxX; px++) {
      float dist = dist2D((float)px, (float)py, cx, cy);
      if (dist <= pulseRadius) {
        float falloff = 1.0f - (dist / pulseRadius);
        float bVal = intensity * powf(falloff, 1.3f);

        uint8_t r, g, b;
        if (isStrong) {
          r = (uint8_t)(bVal * 120.0f);
          g = (uint8_t)(bVal * 230.0f);
          b = (uint8_t)(bVal * 255.0f);
        } else {
          r = (uint8_t)(bVal * 255.0f);
          g = (uint8_t)(bVal * 150.0f);
          b = (uint8_t)(bVal * 30.0f);
        }
        blendPixel(px, py, r, g, b);
      }
    }
  }
}

void updateMagnets() {
  int peakIdx[MAX_MAGNETS] = {-1, -1};
  bool peakIsStrong[MAX_MAGNETS] = {false, false};
  int foundCount = 0;

  // 1. Első mágnes keresése (egyedi csúcs VAGY 4-es csoportösszeg alapján)
  float bestScore = 0.0f;
  for (int i = 0; i < NUM_SENSORS; i++) {
    float clusterSum = 0.0f;
    for (int j = 0; j < NUM_SENSORS; j++) {
      if (currentDelta[j] <= WEAK_DEADZONE)
        continue;
      if (dist2D(NODE_X[i], NODE_Y[i], NODE_X[j], NODE_Y[j]) <= INTERP_RADIUS) {
        clusterSum += (currentDelta[j] - WEAK_DEADZONE);
      }
    }

    if (currentDelta[i] > WEAK_DETECT_THRESHOLD ||
        clusterSum > WEAK_CLUSTER_SUM) {
      if (currentDelta[i] > bestScore) {
        bestScore = currentDelta[i];
        peakIdx[0] = i;
      }
    }
  }

  if (peakIdx[0] != -1) {
    foundCount = 1;
    peakIsStrong[0] = (currentDelta[peakIdx[0]] >= STRONG_THRESHOLD);

    float exclusionDist = peakIsStrong[0] ? STRONG_EXCLUSION_RADIUS : 16.0f;

    // 2. Második mágnes keresése a kizárási zónán kívül
    float bestSecondScore = 0.0f;
    for (int i = 0; i < NUM_SENSORS; i++) {
      if (i == peakIdx[0])
        continue;
      float d =
          dist2D(NODE_X[i], NODE_Y[i], NODE_X[peakIdx[0]], NODE_Y[peakIdx[0]]);
      if (d < exclusionDist)
        continue;

      float clusterSum = 0.0f;
      for (int j = 0; j < NUM_SENSORS; j++) {
        if (currentDelta[j] <= WEAK_DEADZONE)
          continue;
        float dFromStrong = dist2D(NODE_X[j], NODE_Y[j], NODE_X[peakIdx[0]],
                                   NODE_Y[peakIdx[0]]);
        if (dFromStrong < exclusionDist)
          continue;
        if (dist2D(NODE_X[i], NODE_Y[i], NODE_X[j], NODE_Y[j]) <=
            INTERP_RADIUS) {
          clusterSum += (currentDelta[j] - WEAK_DEADZONE);
        }
      }

      if (currentDelta[i] > WEAK_DETECT_THRESHOLD ||
          clusterSum > WEAK_CLUSTER_SUM) {
        if (currentDelta[i] > bestSecondScore) {
          bestSecondScore = currentDelta[i];
          peakIdx[1] = i;
        }
      }
    }

    if (peakIdx[1] != -1) {
      foundCount = 2;
      peakIsStrong[1] = (currentDelta[peakIdx[1]] >= STRONG_THRESHOLD);
    }
  }

  // 3. Súlypontszámítás (alacsony küszöbbel és lineáris súlyozással, hogy
  // középre is behúzza!)
  float rawX[MAX_MAGNETS] = {0};
  float rawY[MAX_MAGNETS] = {0};
  float rawStrength[MAX_MAGNETS] = {0};

  for (int m = 0; m < foundCount; m++) {
    int p = peakIdx[m];
    // Dinamikus deadzone: csak a csúcs 10%-át vagy minimum 4.0-t vág le -> a
    // szemközti szenzorok is húznak!
    float localDeadzone = max(WEAK_DEADZONE, currentDelta[p] * 0.10f);
    float localMaxDelta = peakIsStrong[m] ? STRONG_MAX_DELTA : WEAK_MAX_DELTA;
    float sumW = 0.0f, sumX = 0.0f, sumY = 0.0f;
    float totalEff = 0.0f;

    for (int i = 0; i < NUM_SENSORS; i++) {
      if (currentDelta[i] <= localDeadzone)
        continue;

      float distToThis = dist2D(NODE_X[i], NODE_Y[i], NODE_X[p], NODE_Y[p]);
      if (distToThis > INTERP_RADIUS)
        continue;

      if (foundCount == 2) {
        int otherP = peakIdx[1 - m];
        float distToOther =
            dist2D(NODE_X[i], NODE_Y[i], NODE_X[otherP], NODE_Y[otherP]);
        if (distToOther < distToThis)
          continue;
      }

      float eff = currentDelta[i] - localDeadzone;
      totalEff += eff;
      float w = powf(eff, WEIGHT_POWER);
      sumW += w;
      sumX += NODE_X[i] * w;
      sumY += NODE_Y[i] * w;
    }

    if (sumW > 0.0f) {
      rawX[m] = sumX / sumW;
      rawY[m] = sumY / sumW;
      float clipped = constrain(totalEff, 0.0f, localMaxDelta);
      rawStrength[m] = constrain(clipped / localMaxDelta, 0.50f, 1.0f);
    }
  }

  // 4. Párosítás és simítás
  bool usedRaw[MAX_MAGNETS] = {false, false};
  for (int slot = 0; slot < MAX_MAGNETS; slot++) {
    if (!magnets[slot].active)
      continue;

    int bestMatch = -1;
    float bestDist = 25.0f;
    for (int m = 0; m < foundCount; m++) {
      if (usedRaw[m])
        continue;
      float d = dist2D(magnets[slot].x, magnets[slot].y, rawX[m], rawY[m]);
      if (d < bestDist) {
        bestDist = d;
        bestMatch = m;
      }
    }

    if (bestMatch != -1) {
      usedRaw[bestMatch] = true;
      magnets[slot].isStrong = peakIsStrong[bestMatch];
      magnets[slot].x += (rawX[bestMatch] - magnets[slot].x) * POS_SMOOTH;
      magnets[slot].y += (rawY[bestMatch] - magnets[slot].y) * POS_SMOOTH;
      magnets[slot].strength +=
          (rawStrength[bestMatch] - magnets[slot].strength) * STRENGTH_SMOOTH;
    } else {
      magnets[slot].strength +=
          (0.0f - magnets[slot].strength) * STRENGTH_SMOOTH;
      if (magnets[slot].strength < 0.04f) {
        magnets[slot].active = false;
        magnets[slot].strength = 0.0f;
      }
    }
  }

  for (int m = 0; m < foundCount; m++) {
    if (usedRaw[m])
      continue;
    for (int slot = 0; slot < MAX_MAGNETS; slot++) {
      if (!magnets[slot].active) {
        magnets[slot].active = true;
        magnets[slot].isStrong = peakIsStrong[m];
        magnets[slot].x = rawX[m];
        magnets[slot].y = rawY[m];
        magnets[slot].strength = rawStrength[m] * 0.5f;
        break;
      }
    }
  }
}

void setup() {
  Serial.begin(115200);
  analogReadResolution(12);
  analogSetAttenuation(ADC_11db);

  for (int i = 0; i < NUM_SENSORS; i++) {
    pinMode(SENSOR_PINS[i], INPUT);
  }

  HUB75_I2S_CFG::i2s_pins _pins = {R1_PIN, G1_PIN,  B1_PIN, R2_PIN, G2_PIN,
                                   B2_PIN, A_PIN,   B_PIN,  C_PIN,  D_PIN,
                                   E_PIN,  LAT_PIN, OE_PIN, CLK_PIN};

  HUB75_I2S_CFG mxconfig(PANEL_RES_X, PANEL_RES_Y, PANEL_CHAIN, _pins);
  // Időzítés finomítása a betűk melletti kóbor pixelek (rezgések) ellen
  mxconfig.i2sspeed = HUB75_I2S_CFG::HZ_8M;
  mxconfig.clkphase = false;
  mxconfig.latch_blanking = 2;

  dma_display = new MatrixPanel_I2S_DMA(mxconfig);

  if (!dma_display->begin()) {
    Serial.println("Hiba a HUB75 kijelzo inicializalasakor!");
    while (1)
      delay(100);
  }

  dma_display->setBrightness8(180);
  dma_display->clearScreen();

  Serial.println("Kalibracio... Tartsd tavol a magneseket!");
  delay(500);

  for (int i = 0; i < NUM_SENSORS; i++) {
    long sum = 0;
    for (int s = 0; s < 250; s++) {
      sum += analogRead(SENSOR_PINS[i]);
      delay(2);
    }
    baseline[i] = (float)sum / 250.0f;
    filteredAdc[i] = baseline[i];
  }
  Serial.println("Kalibracio kesz.");
}

void loop() {
  memset(frameBuffer, 0, sizeof(frameBuffer));

  // 1. Szenzorok beolvasása (32 minta/szenzor)
  for (int i = 0; i < NUM_SENSORS; i++) {
    long rawSum = 0;
    for (int s = 0; s < 32; s++) {
      rawSum += analogRead(SENSOR_PINS[i]);
    }
    float currentRaw = (float)rawSum / 32.0f;
    filteredAdc[i] =
        (EMA_ALPHA * currentRaw) + ((1.0f - EMA_ALPHA) * filteredAdc[i]);
    currentDelta[i] = fabsf(filteredAdc[i] - baseline[i]);
  }

  // 2. Mágnesek pozíciójának frissítése
  updateMagnets();

  bool anyMagnet = (magnets[0].active && magnets[0].strength > 0.05f) ||
                   (magnets[1].active && magnets[1].strength > 0.05f);

  // 3. Dinamikus Ericsson logó + szivárványos felirat, ha nincs mágnes
  float targetLogoAlpha = anyMagnet ? 0.0f : 1.0f;
  idleLogoAlpha += (targetLogoAlpha - idleLogoAlpha) * 0.12f;

  if (idleLogoAlpha > 0.02f) {
    drawEricssonLogo(idleLogoAlpha, flowPhase);
  }

  // 4. Halvány jelölőpontok csak aktív mágneskövetéskor
  if (anyMagnet) {
    uint16_t idleDot = dma_display->color565(20, 20, 35);
    for (int i = 0; i < NUM_SENSORS; i++) {
      frameBuffer[(int)NODE_Y[i]][(int)NODE_X[i]] = idleDot;
    }
  }

  // 5. Áramló fénynyaláb a két mágnes között
  if (magnets[0].active && magnets[1].active && magnets[0].strength > 0.05f &&
      magnets[1].strength > 0.05f) {
    float linkIntensity = (magnets[0].strength + magnets[1].strength) * 0.5f;
    drawFlowingBand(magnets[0].x, magnets[0].y, magnets[1].x, magnets[1].y,
                    linkIntensity, flowPhase);
  }

  // 6. Aktív mágnesek kirajzolása
  for (int m = 0; m < MAX_MAGNETS; m++) {
    if (magnets[m].active && magnets[m].strength > 0.05f) {
      drawActiveNode(magnets[m].x, magnets[m].y, magnets[m].strength, flowPhase,
                     magnets[m].isStrong);
    }
  }

  // 7. Képpuffer kiküldése a HUB75-re
  for (int y = 0; y < PANEL_RES_Y; y++) {
    for (int x = 0; x < PANEL_RES_X; x++) {
      dma_display->drawPixel(x, y, frameBuffer[y][x]);
    }
  }

  // 8. Serial Monitor diagnosztika
  if (millis() - lastDebugMs > 400) {
    lastDebugMs = millis();
    Serial.print("D: ");
    for (int i = 0; i < NUM_SENSORS; i++) {
      Serial.printf("S%d:%.0f ", i, currentDelta[i]);
    }
    for (int m = 0; m < MAX_MAGNETS; m++) {
      if (magnets[m].active) {
        Serial.printf("| %s(%.1f, %.1f) ",
                      magnets[m].isStrong ? "EROS" : "GYENGE", magnets[m].x,
                      magnets[m].y);
      }
    }
    Serial.println();
  }

  flowPhase += FLOW_SPEED;
  if (flowPhase > 628.318f)
    flowPhase -= 628.318f;

  delay(15);
}