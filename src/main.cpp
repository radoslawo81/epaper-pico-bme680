// Jakość powietrza na ePaper 2.66" (152x296, SSD1680) — PORT na Raspberry Pi Pico W.
//
// Wariant pinów: moduł Waveshare Pico-ePaper-2.66 (HAT), ekran na SPI1:
//   DC=GP8, CS=GP9, CLK=GP10, DIN=GP11, RST=GP12, BUSY=GP13.
// Czujnik BME680 na I2C0: SDA=GP4, SCL=GP5 (nie koliduje z SPI1 ekranu).
//
// Indeks jakości powietrza liczy biblioteka **Bosch BSEC** (prawdziwe IAQ 0-500,
// NIŻEJ = LEPIEJ) wraz z CO2-eq, b-VOC-eq oraz stanem kalibracji (iaqAccuracy 0-3).
// BSEC auto-kalibruje się z historii (~4 dni) — na starcie IAQ jest niekalibrowane.
//
// Dane wysyłane są do Home Assistant przez MQTT (patrz ha.cpp). Stan kalibracji
// BSEC zapisujemy do EEPROM (emulacja we flash), żeby przetrwał restart.
//
// Ekran: nagłówek ("Powietrze" + status/kalibracja) i siatka 3x2:
//   wiersz 1: Temp / Wilg / Cisn ; wiersz 2: IAQ / CO2 / bVOC (bez wykresów).
#include <Arduino.h>
#include <Wire.h>
#include <SPI.h>
#include <EEPROM.h>
#include <bsec.h>
#include <GxEPD2_BW.h>
#include <GxEPD2_3C.h>
#include <Fonts/FreeMonoBold9pt7b.h>
#include <Fonts/FreeSansBold9pt7b.h>
#include <Fonts/FreeSansBold12pt7b.h>
#include "ha.h"          // WiFi + MQTT + Home Assistant discovery

// Konfiguracja algorytmu BSEC dopasowana do naszego zestawu:
//   3.3 V zasilania, tryb LP (próbka co 3 s), kalibracja do 4 dni.
// LP (nie ULP!) bo w ULP pierwszy pomiar przychodzi dopiero po ~300 s (5 min) —
// przez te 5 min ekran i HA stoją puste (wygląda jak "nic nie działa"). W LP dane
// pojawiają się w kilka sekund.
//
// WERSJA DWURDZENIOWA (RP2040): pełne odświeżanie 3-kolorowego panelu blokuje pętlę
// ~15-30 s (Busy Timeout). W jednym rdzeniu to zrywało rytm BSEC (bsec=100 = timing
// violation) i KASOWAŁO run-in/accuracy przy KAŻDYM odświeżeniu. Test izolujący (ekran
// wyłączony) potwierdził: acc dochodzi do 3 i SIĘ TRZYMA, gdy ekran nie blokuje pętli.
// Dlatego: rdzeń 0 = tylko BSEC (co 3 s) + MQTT + log, NIGDY nie dotyka ekranu;
// rdzeń 1 (setup1/loop1) = wyłącznie e-Paper. Blokujące odświeżanie na rdzeniu 1 nie
// zaburza rytmu BSEC na rdzeniu 0.
// Config MUSI pasować do trybu subskrypcji (3 s = LP) — inaczej stały timing violation.
// Plik .txt to lista bajtów z biblioteki (src/config/...), wstawiana przez #include.
const uint8_t bsec_config_iaq[] = {
#include "config/generic_33v_3s_4d/bsec_iaq.txt"
};

// ---------- ePaper: moduł Pico-ePaper-2.66 (HAT) na SPI1 ----------
// Piny stałe narzucone przez HAT. CLK/DIN idą przez sprzętowe SPI1 (GP10/GP11),
// reszta to zwykłe GPIO sterowane przez GxEPD2.
#define EPD_DC    8
#define EPD_CS    9
#define EPD_SCK  10      // SPI1 SCK
#define EPD_MOSI 11      // SPI1 TX (DIN)
#define EPD_RST  12
#define EPD_BUSY 13
// MISO nieużywane przez e-papier; parkujemy SPI1 RX na wolnym pinie GP28.
#define EPD_MISO 28

// ---------- I2C0 dla czujnika ----------
#define I2C_SDA   4      // pin 6
#define I2C_SCL   5      // pin 7

// Opcjonalny offset temperatury (samonagrzewanie płytki/czujnika). 0 = bez korekty.
#define TEMP_OFFSET_C  0.0f

// ---------- Rytm pracy ----------
const uint32_t MIN_REFRESH_MS  = 10UL * 60 * 1000;  // ekran nie częściej niż co 10 min (oszczędzanie energii)
const uint32_t MAX_REFRESH_MS  = 30UL * 60 * 1000;  // ...i przynajmniej co 15 min (panel 3-kolor nie lubi częstych odświeżeń)
// Zapis stanu BSEC do EEPROM: pierwszy gdy tylko accuracy>=1, przy KAŻDYM wzroście
// accuracy, a poza tym co 6 h. Dzięki temu postęp kalibracji/run-in przeżywa restart
// (wcześniej zapis dopiero przy acc>=3 — który nigdy nie następował, więc po każdym
// resecie run-in startował od zera).
const uint32_t STATE_SAVE_PERIOD_MS = 360UL * 60 * 1000;

// ---------- Układ EEPROM (emulacja we flash) ----------
// [0]                     = znacznik ważności stanu BSEC (==BSEC_MAX_STATE_BLOB_SIZE)
// [1 .. BLOB]             = stan kalibracji BSEC
// [BLOB+1 .. BLOB+2]      = licznik restartów (uint16, do diagnostyki resetów)
const uint16_t EE_BOOTCNT_ADDR = BSEC_MAX_STATE_BLOB_SIZE + 1;
const uint16_t EE_SIZE         = BSEC_MAX_STATE_BLOB_SIZE + 1 + 2;

// ---------- Panel ----------
#if defined(PANEL_BWR)
GxEPD2_3C<GxEPD2_266c, GxEPD2_266c::HEIGHT> display(
    GxEPD2_266c(EPD_CS, EPD_DC, EPD_RST, EPD_BUSY));
#define ACCENT GxEPD_RED
#else
GxEPD2_BW<GxEPD2_266_BN, GxEPD2_266_BN::HEIGHT> display(
    GxEPD2_266_BN(EPD_CS, EPD_DC, EPD_RST, EPD_BUSY));
#define ACCENT GxEPD_BLACK
#endif

// ---------- BSEC ----------
Bsec iaqSensor;
volatile bool bmeOk = false;     // czytane przez rdzeń 1 (ekran) -> volatile
uint8_t bmeAddr = 0;             // 0x76 lub 0x77

// Zapisywany stan kalibracji BSEC (EEPROM).
uint8_t  bsecState[BSEC_MAX_STATE_BLOB_SIZE] = {0};
bool     stateSaved = false;      // czy zapisano juz stan kalibracji do EEPROM
uint8_t  lastSavedAcc = 0;        // ostatnia accuracy zapisana do EEPROM
uint32_t lastStateSaveMs = 0;     // millis() ostatniego zapisu (harmonogram 6h)
uint16_t bootCount = 0;           // licznik restartów (z EEPROM) — diagnostyka resetów

// ---------- Ostatnie odczyty ----------
// UWAGA: wartości cur* liczy rdzeń 0 (BSEC), a odczytuje rdzeń 1 (ekran). Oznaczone
// volatile, żeby kompilator nie buforował ich między rdzeniami. Pojedynczy float/uint8
// bywa odczytany "w pół zapisu", ale najwyżej raz na 5 min pokaże jedną błędną cyfrę —
// kosmetyka, bez wpływu na BSEC/HA. Mutex byłby tu przerostem formy.
volatile float   curTemp = 0;    // [C] (kompensowana)
volatile float   curHum  = 0;    // [%] (kompensowana)
volatile float   curPres = 0;    // [hPa]
float            curGas  = 0;    // rezystancja gazu [Ohm] (tylko rdzeń 0 -> HA)
volatile float   curIaq  = 0;    // IAQ 0..500 (niżej = lepiej)
volatile float   curCo2  = 0;    // CO2-eq [ppm]
volatile float   curVoc  = 0;    // b-VOC-eq [ppm]
volatile uint8_t curAcc  = 0;    // dokładność/kalibracja 0..3
// Dodatkowe wyjścia BSEC (eksport do HA, nie na ekran):
float   curStaticIaq = 0;        // Static IAQ (nieskalowany)
float   curRawTemp   = 0;        // surowa temperatura [C]
float   curRawHum    = 0;        // surowa wilgotność [%]
float   curStab      = 0;        // Stabilization status (0/1)
float   curRunIn     = 0;        // Run-in status (0/1)
float   curGasPct    = 0;        // gas percentage [%]
volatile bool curValid = false;  // czy mamy świeży odczyt z BSEC (czyta też rdzeń 1)

// Co jest pokazane na ekranie (do wykrycia zmiany)
float    shownTemp = -999, shownHum = -999, shownPres = -999, shownIaq = -999;
float    shownCo2 = -999, shownVoc = -999;
uint8_t  shownAcc = 255;
bool     shownValidOnce = false;
uint32_t lastRefresh = 0;

// 6-stopniowa skala jakości powietrza wg datasheetu BME680 (IAQ, niżej = lepiej).
const char* iaqWord(float v) {
  if (v <= 50)  return "dobra";
  if (v <= 100) return "przec.";     // przeciętna
  if (v <= 150) return "lekko zla";
  if (v <= 200) return "zla";
  if (v <= 300) return "gorsza";
  return "b.zla";
}

// Tekst w nagłówku (i status do HA): dopóki BSEC nie skalibrowany (acc<3) pokazujemy
// postęp kalibracji "kal n/3", potem słowny opis jakości. Liczba IAQ i tak jest w siatce.
String headerAqText() {
  if (!bmeOk || !curValid) return "--";
  if (curAcc < 3) return "kal " + String(curAcc) + "/3";
  return iaqWord(curIaq);
}

void startI2C() {
  Wire.setSDA(I2C_SDA);           // I2C0 na GP4/GP5 (arduino-pico)
  Wire.setSCL(I2C_SCL);
  Wire.begin();
  Wire.setClock(100000);
}

// Zgłoś stan BSEC/BME68x do Monitora (bez zatrzymywania programu).
bool bsecStatusOk(const char* where) {
  bool ok = true;
  if (iaqSensor.bsecStatus != BSEC_OK) {
    Serial.printf("BSEC %s: status=%d\n", where, (int)iaqSensor.bsecStatus);
    if (iaqSensor.bsecStatus < BSEC_OK) ok = false;
  }
  if (iaqSensor.bme68xStatus != BME68X_OK) {
    Serial.printf("BME68x %s: status=%d\n", where, (int)iaqSensor.bme68xStatus);
    if (iaqSensor.bme68xStatus < BME68X_OK) ok = false;
  }
  return ok;
}

// Subskrybowane wyjścia BSEC (tryb LP = próbka co 3 s; dane od razu po starcie).
bool subscribeOutputs() {
  bsec_virtual_sensor_t sensorList[] = {
    BSEC_OUTPUT_IAQ,
    BSEC_OUTPUT_STATIC_IAQ,
    BSEC_OUTPUT_CO2_EQUIVALENT,
    BSEC_OUTPUT_BREATH_VOC_EQUIVALENT,
    BSEC_OUTPUT_RAW_TEMPERATURE,
    BSEC_OUTPUT_RAW_PRESSURE,
    BSEC_OUTPUT_RAW_HUMIDITY,
    BSEC_OUTPUT_RAW_GAS,
    BSEC_OUTPUT_STABILIZATION_STATUS,
    BSEC_OUTPUT_RUN_IN_STATUS,
    BSEC_OUTPUT_SENSOR_HEAT_COMPENSATED_TEMPERATURE,
    BSEC_OUTPUT_SENSOR_HEAT_COMPENSATED_HUMIDITY,
    BSEC_OUTPUT_GAS_PERCENTAGE,
  };
  iaqSensor.updateSubscription(sensorList, sizeof(sensorList) / sizeof(sensorList[0]),
                               BSEC_SAMPLE_RATE_LP);
  return bsecStatusOk("subscribe");
}

void loadState();   // definicja nizej; startBSEC wola ja miedzy setConfig a subscribe

bool startBSEC() {
  const uint8_t addrs[] = {0x76, 0x77};
  for (uint8_t a : addrs) {
    iaqSensor.begin(a, Wire);
    if (!bsecStatusOk("begin")) {
      Serial.printf("BSEC: brak odpowiedzi na 0x%02X\n", a);
      continue;
    }
    Serial.printf("BSEC wersja %d.%d.%d.%d\n",
                  iaqSensor.version.major, iaqSensor.version.minor,
                  iaqSensor.version.major_bugfix, iaqSensor.version.minor_bugfix);

    // Kolejnosc zalecana przez Bosch: begin -> setConfig -> setState -> updateSubscription.
    iaqSensor.setConfig(bsec_config_iaq);   // config 3.3V/LP(3s)/4d
    Serial.print("BSEC setConfig: ");
    Serial.println(bsecStatusOk("setConfig") ? "OK" : "BLAD (config nie zaladowany!)");

    loadState();                            // wczytaj zapisana kalibracje PRZED subskrypcja

    if (subscribeOutputs()) {
      bmeAddr = a;
      iaqSensor.setTemperatureOffset(TEMP_OFFSET_C);
      Serial.printf("BSEC OK na 0x%02X (tryb LP, probka co 3s)\n", a);
      return true;
    }
  }
  return false;
}

void scanI2C() {
  Serial.println("Skan I2C:");
  for (uint8_t a = 1; a < 127; a++) {
    Wire.beginTransmission(a);
    if (Wire.endTransmission() == 0) Serial.printf("  znaleziono 0x%02X\n", a);
  }
}

// ---------- Stan kalibracji BSEC w EEPROM ----------
void loadState() {
  if (EEPROM.read(0) == BSEC_MAX_STATE_BLOB_SIZE) {
    Serial.println("BSEC: wczytuje stan kalibracji z EEPROM");
    for (uint16_t i = 0; i < BSEC_MAX_STATE_BLOB_SIZE; i++)
      bsecState[i] = EEPROM.read(i + 1);
    iaqSensor.setState(bsecState);
    bsecStatusOk("setState");
  } else {
    Serial.println("BSEC: brak zapisanego stanu, zaczynam od zera");
    for (uint16_t i = 0; i < BSEC_MAX_STATE_BLOB_SIZE + 1; i++) EEPROM.write(i, 0);
    EEPROM.commit();
  }
}

void updateState() {
  // UWAGA (RP2040/arduino-pico): EEPROM.commit() zapisuje caly sektor Flasha i na
  // czas kasowania wstrzymuje przerwania (moze zaklocic WiFi/BSEC). Dlatego zapisujemy
  // RZADKO: raz gdy kalibracja ruszy (acc>=1), przy KAZDYM wzroscie accuracy i poza tym
  // co 6 h. Harmonogram liczony od CZASU ostatniego zapisu (nie licznik*okres).
  uint32_t now = millis();
  bool doSave = false;
  const char* why = "";
  if (!stateSaved) {
    if (curAcc >= 1) { doSave = true; why = "pierwszy (acc>=1)"; }
  } else if (curAcc > lastSavedAcc) {
    doSave = true; why = "wzrost accuracy";
  } else if (now - lastStateSaveMs >= STATE_SAVE_PERIOD_MS) {
    doSave = true; why = "okresowy 6h";
  }
  if (!doSave) return;

  iaqSensor.getState(bsecState);
  if (!bsecStatusOk("getState")) return;
  for (uint16_t i = 0; i < BSEC_MAX_STATE_BLOB_SIZE; i++) EEPROM.write(i + 1, bsecState[i]);
  EEPROM.write(0, BSEC_MAX_STATE_BLOB_SIZE);
  // NIE owijać w idleOtherCore()/resumeOtherCore()! EEPROM.commit() w arduino-pico SAM
  // robi noInterrupts()+idleOtherCore()+zapis flasha+resumeOtherCore()+interrupts().
  // Ręczne owinięcie = PODWÓJNY lockout rdzenia 1: wewnętrzne idleOtherCore() czeka w
  // kółko na ACK z już zaparkowanego rdzenia (z wyłączonymi przerwaniami) -> zawieszenie
  // całego Pico i padnięcie USB (to był błąd: zwis po ~5 min, gdy acc 2->3 wyzwalał zapis).
  // Rozłącz radio na czas zapisu Flasha: zawieszenia Pico pojawiały się właśnie przy
  // pierwszym zapisie stanu (acc 0->1, ~3-4 min po starcie), gdy WiFi/MQTT były aktywne.
  // Przy starcie (bez aktywnego WiFi) ten sam commit działa poprawnie.
  haSuspendForFlash();
  rp2040.wdt_reset();
  EEPROM.commit();   // multicore-safe wewnętrznie
  rp2040.wdt_reset();
  stateSaved = true;
  lastSavedAcc = curAcc;
  lastStateSaveMs = now;
  Serial.print("BSEC: ZAPIS stanu do EEPROM, acc="); Serial.print(curAcc);
  Serial.print(" ("); Serial.print(why); Serial.println(")");
}

void printRight(const String& s, int rightX, int y, uint16_t color) {
  int16_t bx, by; uint16_t bw, bh;
  display.getTextBounds(s, 0, 0, &bx, &by, &bw, &bh);
  display.setTextColor(color);
  display.setCursor(rightX - bw, y);
  display.print(s);
}

void drawScreen() {
  const int W = display.width();   // 296
  const int H = display.height();  // 152

  display.setFullWindow();
  display.firstPage();
  do {
    display.fillScreen(GxEPD_WHITE);
    display.drawRect(0, 0, W, H, GxEPD_BLACK);

    // --- Nagłówek: tytuł + opis jakości / stan kalibracji po prawej ---
    display.setFont(&FreeSansBold9pt7b);
    display.setTextColor(GxEPD_BLACK);
    display.setCursor(6, 15);
    display.print("Powietrze");

    display.setFont(&FreeMonoBold9pt7b);
    printRight(headerAqText(), W - 6, 15, ACCENT);
    display.fillRect(6, 19, W - 12, 2, ACCENT);

    // --- Siatka 3x2 ---
    //   wiersz 1: Temp / Wilg / Cisn
    //   wiersz 2: IAQ  / CO2  / bVOC
    // Każda komórka: etykieta+jednostka (mała czcionka) i wartość (duża) pod nią.
    const int colX[3] = {6, 102, 196};
    const int lab1 = 46,  val1 = 70;     // wiersz 1
    const int lab2 = 102, val2 = 126;    // wiersz 2

    // Etykieta na CZERWONO (ACCENT, mała). Wartość CZARNA duża (12pt), jednostka
    // ZARAZ ZA wartością ale mniejszą czcionką (9pt) — inaczej "600 ppm"/"0.50 ppm"
    // nie mieszczą się w kolumnie i nachodzą na siebie.
    auto cell = [&](int x, int labY, int valY, const char* label,
                    const String& value, const char* unit) {
      display.setFont(&FreeMonoBold9pt7b);
      display.setTextColor(ACCENT);
      display.setCursor(x, labY);
      display.print(label);
      display.setFont(&FreeSansBold12pt7b);
      display.setTextColor(GxEPD_BLACK);
      display.setCursor(x, valY);
      display.print(value);
      if (unit[0]) {
        display.setFont(&FreeMonoBold9pt7b);
        display.print(" ");
        display.print(unit);
      }
    };

    bool ok = bmeOk && curValid;
    // Wartość = sama liczba; jednostkę przekazujemy osobno (mały font). IAQ bez jednostki.
    String tStr = ok ? String(curTemp, 1)            : String("--");
    String hStr = ok ? String((int)(curHum + 0.5f))  : String("--");
    String pStr = ok ? String((int)(curPres + 0.5f)) : String("--");
    String qStr = ok ? String((int)(curIaq + 0.5f))  : String("--");
    String cStr = ok ? String((int)(curCo2 + 0.5f))  : String("--");
    String vStr = ok ? String(curVoc, 2)             : String("--");

    cell(colX[0], lab1, val1, "Temp", tStr, ok ? "C"   : "");
    cell(colX[1], lab1, val1, "Wilg", hStr, ok ? "%"   : "");
    cell(colX[2], lab1, val1, "Cisn", pStr, ok ? "hPa" : "");
    cell(colX[0], lab2, val2, "IAQ",  qStr, "");
    cell(colX[1], lab2, val2, "CO2",  cStr, ok ? "ppm" : "");
    cell(colX[2], lab2, val2, "bVOC", vStr, ok ? "ppm" : "");

  } while (display.nextPage());

  display.hibernate();
  shownTemp = curTemp;
  shownHum  = curHum;
  shownPres = curPres;
  shownIaq  = curIaq;
  shownCo2  = curCo2;
  shownVoc  = curVoc;
  shownAcc  = curAcc;
  if (curValid) shownValidOnce = true;
  lastRefresh = millis();
}

// Odczyt nowych wyjść BSEC (wywoływany po iaqSensor.run()==true).
void readOutputs() {
  curTemp = iaqSensor.temperature;
  curHum  = iaqSensor.humidity;
  curPres = iaqSensor.pressure / 100.0f;      // Pa -> hPa
  curGas  = iaqSensor.gasResistance;          // Ohm
  curIaq  = iaqSensor.iaq;                     // 0..500
  curAcc  = iaqSensor.iaqAccuracy;            // 0..3
  curCo2  = iaqSensor.co2Equivalent;          // ppm
  curVoc  = iaqSensor.breathVocEquivalent;    // ppm
  curStaticIaq = iaqSensor.staticIaq;
  curRawTemp   = iaqSensor.rawTemperature;
  curRawHum    = iaqSensor.rawHumidity;
  curStab      = iaqSensor.stabStatus;
  curRunIn     = iaqSensor.runInStatus;
  curGasPct    = iaqSensor.gasPercentage;
  curValid = true;

  // PELNA DIAGNOSTYKA co probke (RP2040: brak %f w printf -> Serial.print(float,n)).
  // Klucz do diagnozy kalibracji: runin/stab/acc + rezystancja gazu + statusy.
  Serial.print("[diag] up="); Serial.print(millis() / 1000);
  Serial.print("s boot=");    Serial.print(bootCount);
  Serial.print(" valid=");    Serial.print(curValid);
  Serial.print(" | acc=");    Serial.print(curAcc);
  Serial.print(" stab=");     Serial.print(curStab, 0);
  Serial.print(" runin=");    Serial.print(curRunIn, 0);
  Serial.print(" | IAQ=");    Serial.print(curIaq, 1);
  Serial.print(" sIAQ=");     Serial.print(curStaticIaq, 1);
  Serial.print(" CO2=");      Serial.print(curCo2, 0);
  Serial.print(" bVOC=");     Serial.print(curVoc, 2);
  Serial.print(" gas%=");     Serial.print(curGasPct, 1);
  Serial.print(" | T=");      Serial.print(curTemp, 2);
  Serial.print(" RH=");       Serial.print(curHum, 1);
  Serial.print(" P=");        Serial.print(curPres, 1);
  Serial.print(" rawT=");     Serial.print(curRawTemp, 2);
  Serial.print(" rawRH=");    Serial.print(curRawHum, 1);
  Serial.print(" gasOhm=");   Serial.print(curGas, 0);
  Serial.print(" | bsec=");   Serial.print((int)iaqSensor.bsecStatus);
  Serial.print(" bme68x=");   Serial.print((int)iaqSensor.bme68xStatus);
  Serial.print(" mqtt=");     Serial.println(haConnected());
}

void setup() {
  Serial.begin(115200);
  Serial.println();
  Serial.println("ePaper 2.66 + BME680 (BSEC: IAQ/CO2/bVOC) - Pico W start");

  EEPROM.begin(EE_SIZE);

  // Licznik restartów: jeśli rośnie w czasie = Pico się resetuje (a reset kasuje
  // run-in BSEC). Trzymany we flash, więc przeżywa reset, ale NIE reflash/wgranie.
  bootCount  = (uint16_t)EEPROM.read(EE_BOOTCNT_ADDR) |
               ((uint16_t)EEPROM.read(EE_BOOTCNT_ADDR + 1) << 8);
  bootCount++;
  EEPROM.write(EE_BOOTCNT_ADDR,     (uint8_t)(bootCount & 0xFF));
  EEPROM.write(EE_BOOTCNT_ADDR + 1, (uint8_t)(bootCount >> 8));
  EEPROM.commit();
  Serial.print("Licznik uruchomien (od ostatniego wgrania): ");
  Serial.println(bootCount);

  haBegin();   // start WiFi (nieblokujący) — łączy się w tle podczas kalibracji

  startI2C();
  scanI2C();
  bmeOk = startBSEC();   // begin -> setConfig -> loadState -> subscribe (wewnatrz)
  // Sprzętowy watchdog (max ~8.3 s na RP2040): karmiony w loop() rdzenia 0. Jeśli rdzeń 0
  // się zawiesi (np. przy zapisie Flasha albo w stosie WiFi), Pico zrestartuje się samo,
  // zamiast godzinami pokazywać zamrożony obraz bez wysyłki do HA.
  // WYŁĄCZONE 2026-12-09: watchdog restartował Pico zaraz po połączeniu z MQTT
  // (jakieś wywołanie sieciowe blokuje > 8 s). Wraca, gdy znajdziemy blokujące miejsce.
  // rp2040.wdt_begin(8000);

  // UWAGA: ekranu NIE inicjujemy tutaj. Panel obsługuje WYŁĄCZNIE rdzeń 1 (setup1/loop1),
  // który startuje automatycznie PO powrocie z setup(). Dzięki temu blokujące odświeżanie
  // e-Papieru (~15-30 s) nigdy nie zatrzymuje pętli BSEC na rdzeniu 0.
}

void loop() {
  uint32_t now = millis();

  rp2040.wdt_reset();   // watchdog: rdzeń 0 żyje
  haLoop();   // utrzymanie WiFi/MQTT (nieblokujące)

  if (!bmeOk) {
    // Spróbuj ponownie zainicjować czujnik co ~5 s.
    static uint32_t lastTry = 0;
    if (now - lastTry >= 5000) {
      lastTry = now;
      bmeOk = startBSEC();
    }
    return;
  }

  // BSEC sam pilnuje rytmu (LP = 3 s). run() zwraca true, gdy są nowe dane.
  if (iaqSensor.run()) {
    readOutputs();
    updateState();

    // Wyślij KOMPLET wyjść BSEC do Home Assistant (osobne encje).
    HaReadings r;
    r.temp = curTemp; r.hum = curHum; r.pres = curPres;
    r.iaq = curIaq;   r.acc = curAcc; r.staticIaq = curStaticIaq;
    r.co2 = curCo2;   r.bvoc = curVoc;
    r.rawTemp = curRawTemp; r.rawHum = curRawHum;
    r.gasOhm = curGas;
    r.stabStatus = curStab; r.runInStatus = curRunIn;
    r.gasPercentage = curGasPct;
    String statusStr = headerAqText();      // utrzymaj String przy życiu do końca wywołania
    r.status = statusStr.c_str();
    haPublish(curValid, r);
  } else {
    // run()==false to NORMA między próbkami (LP = 3 s). bme68xStatus=2
    // (BME68X_W_NO_NEW_DATA) to zwykłe "jeszcze nie ma danych", nie błąd.
    // Zgłaszaj tylko realne błędy (status < 0) i z ogranicznikiem, żeby nie
    // zalewać monitora tysiącami linii na sekundę.
    static uint32_t lastErrLog = 0;
    if ((iaqSensor.bsecStatus < BSEC_OK || iaqSensor.bme68xStatus < BME68X_OK) &&
        now - lastErrLog >= 2000) {
      lastErrLog = now;
      bsecStatusOk("run");
    }
  }

  // Heartbeat co 10 s: czytelny stan niezależnie od przewijania monitora.
  static uint32_t lastBeat = 0;
  if (now - lastBeat >= 10000) {
    lastBeat = now;
    // RP2040: brak %f w printf -> float przez Serial.print(x, n).
    Serial.print("[hb] bmeOk=");  Serial.print(bmeOk);
    Serial.print(" valid=");      Serial.print(curValid);
    Serial.print(" addr=0x");     Serial.print(bmeAddr, HEX);
    Serial.print(" T=");          Serial.print(curTemp, 1);
    Serial.print(" RH=");         Serial.print(curHum, 0);
    Serial.print(" P=");          Serial.print(curPres, 0);
    Serial.print(" acc=");        Serial.print(curAcc);
    Serial.print(" IAQ=");        Serial.print(curIaq, 0);
    Serial.print(" bsec=");       Serial.print((int)iaqSensor.bsecStatus);
    Serial.print(" bme68x=");     Serial.print((int)iaqSensor.bme68xStatus);
    Serial.print(" mqtt=");       Serial.print(haConnected());
    Serial.print(" stab=");       Serial.print(curStab, 0);
    Serial.print(" runin=");      Serial.print(curRunIn, 0);
    Serial.print(" boot=");       Serial.print(bootCount);
    Serial.print(" up=");         Serial.print(now / 1000); Serial.println("s");
  }

  // Rdzeń 0 NIGDY nie dotyka ekranu — to zadanie rdzenia 1 (loop1 poniżej).
}

// ======================= RDZEŃ 1: wyłącznie e-Paper =======================
// setup1()/loop1() uruchamia automatycznie rdzeń 1 RP2040 (arduino-pico), PO zakończeniu
// setup() na rdzeniu 0. Cała obsługa panelu (SPI1 + GxEPD2) żyje tutaj, więc blokujące
// odświeżanie (Busy Timeout do 30 s) nie wstrzymuje pętli BSEC na rdzeniu 0.

void setup1() {
  // SPI1 dla e-Papieru (HAT: SCK=GP10, DIN/TX=GP11; RX parkujemy na wolnym GP28).
  SPI1.setSCK(EPD_SCK);
  SPI1.setTX(EPD_MOSI);
  SPI1.setRX(EPD_MISO);
  display.epd2.selectSPI(SPI1, SPISettings(4000000, MSBFIRST, SPI_MODE0));
  display.init(115200, true, 2, false);
  display.setRotation(1);
  drawScreen();   // pierwszy obraz (na starcie "--", zanim BSEC poda dane)
}

void loop1() {
  uint32_t now   = millis();
  uint32_t since = now - lastRefresh;

  // Pierwsze prawdziwe dane -> odśwież natychmiast (pomijając limit MIN).
  bool firstData = curValid && !shownValidOnce;

  // Czy wartości zmieniły się na tyle, by warto było przerysować (progi dobrane tak,
  // żeby nie odświeżać panelu 3-kolor przy drganiu ostatniej cyfry).
  bool bigChange =
      fabsf(curTemp - shownTemp) >= 0.3f  ||
      fabsf(curHum  - shownHum)  >= 2.0f  ||
      fabsf(curPres - shownPres) >= 1.0f  ||
      fabsf(curIaq  - shownIaq)  >= 5.0f  ||
      fabsf(curCo2  - shownCo2)  >= 20.0f ||
      fabsf(curVoc  - shownVoc)  >= 0.1f  ||
      curAcc != shownAcc;

  // Odśwież gdy: pierwsze dane | istotna zmiana i minęło >= MIN | awaryjnie co MAX.
  if (firstData || (bigChange && since >= MIN_REFRESH_MS) || since >= MAX_REFRESH_MS) {
    Serial.println("Odswiezam ekran (rdzen 1)...");
    drawScreen();   // blokuje TYLKO rdzeń 1; rdzeń 0 liczy BSEC dalej
  }

  delay(200);   // nie odpytujemy warunków częściej niż ~5x/s
}
