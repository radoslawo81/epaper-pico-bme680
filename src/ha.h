// WiFi + MQTT z auto-wykrywaniem (discovery) dla Home Assistant.
//
// Odpowiada za połączenie z WiFi, utrzymanie sesji MQTT, rozgłoszenie konfiguracji
// encji (auto-discovery) oraz wysyłanie pomiarów. Logika czujnika/ekranu zostaje w main.cpp.
#pragma once
#include <Arduino.h>

// Komplet wyjść BSEC wysyłanych do Home Assistant (każde jako osobna encja).
struct HaReadings {
  float   temp;          // komp. temperatura [°C]
  float   hum;           // komp. wilgotność [%]
  float   pres;          // ciśnienie [hPa]
  float   iaq;           // IAQ 0..500 (niżej = lepiej)
  uint8_t acc;           // IAQ accuracy / kalibracja 0..3
  float   staticIaq;     // Static IAQ (nieskalowany)
  float   co2;           // CO2-eq [ppm]
  float   bvoc;          // breath VOC-eq [ppm]
  float   rawTemp;       // surowa temperatura [°C]
  float   rawHum;        // surowa wilgotność [%]
  float   gasOhm;        // rezystancja gazu [Ω]
  float   stabStatus;    // stabilization status (0/1)
  float   runInStatus;   // run-in status (0/1)
  float   gasPercentage; // gas percentage [%]
  const char* status;    // krótki opis stanu (tekst)
};

// Wywołaj raz w setup() (po Serial.begin). Startuje łączenie z WiFi (nieblokujące).
void haBegin();

// Wywołuj często w loop(). Utrzymuje WiFi/MQTT, wysyła discovery po pierwszym połączeniu.
void haLoop();

// Wyślij bieżące pomiary do Home Assistant.
//   valid - gdy false, wysyłany jest tylko status (reszta encji zachowuje ostatnią wartość).
void haPublish(bool valid, const HaReadings& r);

// Rozłącz MQTT i WiFi na czas zapisu do Flasha (EEPROM.commit). haLoop() sam połączy
// się ponownie zaraz potem. Zapis z aktywnym radiem CYW43 to podejrzany powód zawieszeń.
void haSuspendForFlash();

// Czy jest połączenie z brokerem MQTT (do pokazania na ekranie, opcjonalnie).
bool haConnected();
