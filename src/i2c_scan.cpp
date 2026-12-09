// Diagnostyka I2C + surowy zrzut BME680 (env PlatformIO "i2cscan") — Raspberry Pi Pico W.
// Nie rysuje nic na ekranie, nie używa bibliotek czujnika. Wszystko w Monitorze (115200).
//
// 1. Stan linii SDA(GP4)/SCL(GP5) i skan adresów.
// 2. Potwierdzenie BME680 (0x76/0x77): rejestr CHIP_ID (0xD0) powinien dać 0x61.
//    (BME280 dałby 0x60 - czyli łatwo odróżnić pomyłkę modułu.)
#include <Arduino.h>
#include <Wire.h>

#define I2C_SDA 4    // pin 6
#define I2C_SCL 5    // pin 7
#define EPD_CS  9    // HAT: CS ekranu — trzymamy HIGH (I2C i tak jest na innej magistrali)

#define BME_REG_CHIP_ID  0xD0   // oczekiwane 0x61 (BME680); 0x60 = BME280 (inny czujnik!)
uint8_t bmeAddr = 0;

void checkIdle() {
  auto pulledUp = [](uint8_t pin) {
    pinMode(pin, OUTPUT); digitalWrite(pin, LOW); delay(1);
    pinMode(pin, INPUT);  delayMicroseconds(50);
    return digitalRead(pin);
  };
  int sda = pulledUp(I2C_SDA), scl = pulledUp(I2C_SCL);
  Serial.printf("Stan linii: SDA(GP4)=%s  SCL(GP5)=%s %s\n",
                sda ? "HIGH" : "LOW", scl ? "HIGH" : "LOW",
                (sda && scl) ? "(OK, sa podciagniecia)" : "(!! brak podciagniecia/zasilania)");
}

void scanBus() {
  Wire.setSDA(I2C_SDA);
  Wire.setSCL(I2C_SCL);
  Wire.begin();
  Wire.setClock(100000);
  Serial.print("Adresy na magistrali:");
  bmeAddr = 0;
  for (uint8_t a = 1; a < 127; a++) {
    Wire.beginTransmission(a);
    if (Wire.endTransmission() == 0) {
      Serial.printf(" 0x%02X", a);
      if (a == 0x76 || a == 0x77) { Serial.print("(BME)"); bmeAddr = a; }
    }
  }
  Serial.println();
}

uint8_t bmeRead(uint8_t reg) {
  Wire.beginTransmission(bmeAddr); Wire.write(reg);
  if (Wire.endTransmission(false) != 0) return 0xFF;
  Wire.requestFrom((int)bmeAddr, 1);
  return Wire.available() ? Wire.read() : 0xFF;
}

void dumpBME() {
  if (!bmeAddr) { Serial.println("--- BME680: brak na magistrali (0x76/0x77) ---"); return; }
  Serial.printf("--- BME680 (0x%02X) ---\n", bmeAddr);
  uint8_t id = bmeRead(BME_REG_CHIP_ID);
  const char* note;
  if (id == 0x61)      note = "(OK, to BME680)";
  else if (id == 0x60) note = "(!! to BME280 - inny czujnik, nie BME680)";
  else if (id == 0xFF) note = "(!! brak odpowiedzi - sprawdz zasilanie/polaczenia)";
  else                 note = "(!! nieoczekiwany - sprawdz modul)";
  Serial.printf("  CHIP_ID (0xD0) = 0x%02X %s\n", id, note);
}

void setup() {
  Serial.begin(115200);
  delay(500);
  pinMode(EPD_CS, OUTPUT);
  digitalWrite(EPD_CS, HIGH);
  Serial.println("\n\n=== Diagnostyka I2C + surowy zrzut BME680 (Pico W) ===");
}

void loop() {
  Serial.printf("\n======== t=%lus ========\n", millis() / 1000);
  checkIdle();
  scanBus();
  dumpBME();
  delay(5000);
}
