#include <Adafruit_BME280.h>
#include <Adafruit_Sensor.h>
#include <Arduino.h>
#include <Wire.h>


// --- I2C LÁBAK (ESP32-C3 Super Mini) ---
#define I2C_SDA 5
#define I2C_SCL 6

// --- RGB LED LÁBAK (Közös katódos LED) ---
#define LED_R_PIN 2
#define LED_G_PIN 3
#define LED_B_PIN 4

// --- PWM CSATORNÁK ---
#define PWM_FREQ 5000
#define PWM_RES 8

Adafruit_BME280 bme;

// RGB szín beállítása (0..255)
void setRGB(uint8_t r, uint8_t g, uint8_t b) {
  // Közös katódos LED esetén:
  ledcWrite(0, r);
  ledcWrite(1, g);
  ledcWrite(2, b);

  // Ha közös anódos (+3.3V) a LED-ed, cseréld le a fenti 3 sort erre:
  // ledcWrite(0, 255 - r);
  // ledcWrite(1, 255 - g);
  // ledcWrite(2, 255 - b);
}

void setup() {
  Serial.begin(115200);
  delay(1500); // Várakozás az ESP32-C3 natív USB soros portjára

  // RGB PWM csatornák inicializálása
  ledcSetup(0, PWM_FREQ, PWM_RES);
  ledcSetup(1, PWM_FREQ, PWM_RES);
  ledcSetup(2, PWM_FREQ, PWM_RES);

  ledcAttachPin(LED_R_PIN, 0);
  ledcAttachPin(LED_G_PIN, 1);
  ledcAttachPin(LED_B_PIN, 2);

  // Rövid RGB önteszt indításkor
  setRGB(120, 0, 0);
  delay(250);
  setRGB(0, 120, 0);
  delay(250);
  setRGB(0, 0, 120);
  delay(250);
  setRGB(0, 0, 0);

  // I2C busz indítása a megadott lábakon
  Wire.begin(I2C_SDA, I2C_SCL);

  // BME280 inicializálása (0x76 vagy 0x77 címen)
  if (!bme.begin(0x76, &Wire)) {
    if (!bme.begin(0x77, &Wire)) {
      Serial.println("Hiba: Nem talalhato BME280 szenzor! Ellenorizd az "
                     "SDA/SCL bekotest.");
      while (1) {
        // Piros villogás hiba esetén
        setRGB(150, 0, 0);
        delay(300);
        setRGB(0, 0, 0);
        delay(300);
      }
    }
  }

  Serial.println("BME280 sikeresen inicializalva!");
}

void loop() {
  float temp = bme.readTemperature();
  float hum = bme.readHumidity();
  float pres = bme.readPressure() / 100.0F; // hPa

  Serial.printf(
      "Homerseklet: %.2f °C | Paratartalom: %.1f %% | Legnyomas: %.1f hPa\n",
      temp, hum, pres);

  // Hőmérséklet alapú színkeverés (18°C = tiszta kék -> 23°C = zöld -> 28°C =
  // piros)
  if (temp <= 20.0f) {
    setRGB(0, 40, 180); // Hűvös: kék
  } else if (temp <= 25.0f) {
    // Átmenet kékből zöldbe
    uint8_t green = map((long)(temp * 10), 200, 250, 50, 180);
    uint8_t blue = map((long)(temp * 10), 200, 250, 150, 0);
    setRGB(0, green, blue);
  } else {
    // Átmenet zöldből pirosba (25..30 °C)
    float clamped = constrain(temp, 25.0f, 30.0f);
    uint8_t red = map((long)(clamped * 10), 250, 300, 60, 200);
    uint8_t green = map((long)(clamped * 10), 250, 300, 150, 0);
    setRGB(red, green, 0);
  }

  delay(1000);
}