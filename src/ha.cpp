// Implementacja WiFi + MQTT + Home Assistant discovery (komplet wyjść BSEC).
// Wariant Raspberry Pi Pico W (CYW43, rdzeń arduino-pico).
//
// Model danych w HA:
//  - jeden "device" grupujący wszystkie encje,
//  - jeden temat stanu (JSON) ze wszystkimi polami,
//  - encje czujników odwołują się do pól przez value_template,
//  - temat dostępności (LWT): "online"/"offline".
//
// Nieblokujące: haLoop() próbuje łączyć co kilka sekund i nie zatrzymuje pętli głównej.
#include "ha.h"
#include "secrets.h"
#include <WiFi.h>          // arduino-pico (CYW43) — API zgodne z ESP8266WiFi
#include <PubSubClient.h>

static WiFiClient   wifiClient;
static PubSubClient mqtt(wifiClient);

static char nodeId[40];        // np. "epaper_bme680_a1b2c3"
static char availTopic[80];    // <nodeId>/status  -> "online"/"offline"
static char stateTopic[80];    // <nodeId>/state   -> JSON z pomiarami
static bool discoverySent = false;

// Oszczędzanie energii: pomiary do HA co 10 min (BSEC nadal liczy co 3 s, ekran bez zmian).
// Pierwsza wysyłka zaraz po (ponownym) połączeniu, żeby HA nie czekał 10 min.
static const uint32_t HA_PUBLISH_PERIOD_MS = 10UL * 60 * 1000;
static uint32_t lastPublish = 0;
static bool     publishNow  = true;
static bool     wifiPmSet   = false;   // czy włączono tryb oszczędzania radia CYW43

static uint32_t lastWifiTry = 0;
static uint32_t lastMqttTry = 0;
static uint32_t lastMqttOk  = 0;   // ostatnia chwila z działającym MQTT (watchdog łącza)

// Jeśli WiFi "twierdzi", że jest połączone, a MQTT nie wstaje tyle czasu, to łącze jest
// martwe (np. nieważny lease DHCP po restarcie AP) -> wymuś ponowne skojarzenie z WiFi.
static const uint32_t MQTT_DEAD_WIFI_RESET_MS = 3UL * 60 * 1000;
// Ostateczność: tak długo bez MQTT -> restart całego Pico.
static const uint32_t MQTT_DEAD_REBOOT_MS     = 30UL * 60 * 1000;

// Wysyła jedną konfigurację encji (retained), temat homeassistant/sensor/<nodeId>/<key>/config.
static void publishDiscovery(const char* key, const char* name,
                             const char* devClass, const char* unit,
                             const char* valTpl, const char* icon,
                             const char* entCat, bool measurement) {
  char topic[120];
  snprintf(topic, sizeof(topic), "homeassistant/sensor/%s/%s/config", nodeId, key);

  char dc[56] = "";
  if (devClass) snprintf(dc, sizeof(dc), "\"dev_cla\":\"%s\",", devClass);
  char un[48] = "";
  if (unit && unit[0]) snprintf(un, sizeof(un), "\"unit_of_meas\":\"%s\",", unit);
  char ic[56] = "";
  if (icon && icon[0]) snprintf(ic, sizeof(ic), "\"icon\":\"%s\",", icon);
  char ec[48] = "";
  if (entCat && entCat[0]) snprintf(ec, sizeof(ec), "\"ent_cat\":\"%s\",", entCat);
  const char* sc = measurement ? "\"stat_cla\":\"measurement\"," : "";

  char payload[520];
  snprintf(payload, sizeof(payload),
    "{"
      "\"name\":\"%s\","
      "\"uniq_id\":\"%s_%s\","
      "%s%s%s%s%s"
      "\"stat_t\":\"%s\","
      "\"val_tpl\":\"%s\","
      "\"avty_t\":\"%s\","
      "\"exp_aft\":1500,"   // 25 min bez danych -> encja "niedostępna" (wysyłka co 10 min)
      "\"pl_avail\":\"online\",\"pl_not_avail\":\"offline\","
      "\"dev\":{\"ids\":[\"%s\"],\"name\":\"%s\",\"mf\":\"DIY\",\"mdl\":\"Pico W + BME680 (BSEC)\"}"
    "}",
    name, nodeId, key, dc, un, ic, ec, sc,
    stateTopic, valTpl, availTopic, nodeId, HA_DEVICE_NAME);

  bool ok = mqtt.publish(topic, payload, true);   // retained
  Serial.printf("HA discovery %s -> %s (%u B)\n", key, ok ? "OK" : "BLAD", (unsigned)strlen(payload));
}

static void sendDiscovery() {
  // Główne wielkości
  publishDiscovery("temp",  "Temperatura",        "temperature", "\\u00b0C", "{{ value_json.temp }}",  nullptr,          nullptr,       true);
  publishDiscovery("hum",   "Wilgotnosc",         "humidity",    "%",        "{{ value_json.hum }}",   nullptr,          nullptr,       true);
  publishDiscovery("pres",  "Cisnienie",          "pressure",    "hPa",      "{{ value_json.pres }}",  nullptr,          nullptr,       true);
  publishDiscovery("iaq",   "IAQ",                nullptr,       "",         "{{ value_json.iaq }}",   "mdi:air-filter", nullptr,       true);
  publishDiscovery("siaq",  "Static IAQ",         nullptr,       "",         "{{ value_json.siaq }}",  "mdi:air-filter", nullptr,       true);
  publishDiscovery("co2",   "CO2 eq",             "carbon_dioxide", "ppm",   "{{ value_json.co2 }}",   nullptr,          nullptr,       true);
  publishDiscovery("bvoc",  "Breath VOC eq",      nullptr,       "ppm",      "{{ value_json.bvoc }}",  "mdi:molecule",   nullptr,       true);
  publishDiscovery("gas",   "Rezystancja gazu",   nullptr,       "\\u03a9",  "{{ value_json.gas }}",   "mdi:resistor",   nullptr,       true);
  publishDiscovery("gasp",  "Gas percentage",     nullptr,       "%",        "{{ value_json.gasp }}",  "mdi:percent",    nullptr,       true);
  // Surowe / diagnostyczne
  publishDiscovery("rtemp", "Temp. surowa",       "temperature", "\\u00b0C", "{{ value_json.rtemp }}", nullptr,          "diagnostic",  true);
  publishDiscovery("rhum",  "Wilg. surowa",       "humidity",    "%",        "{{ value_json.rhum }}",  nullptr,          "diagnostic",  true);
  publishDiscovery("acc",   "IAQ accuracy",       nullptr,       "",         "{{ value_json.acc }}",   "mdi:progress-check", "diagnostic", true);
  publishDiscovery("stab",  "Stabilization",      nullptr,       "",         "{{ value_json.stab }}",  "mdi:timer-sand", "diagnostic",  true);
  publishDiscovery("runin", "Run-in",             nullptr,       "",         "{{ value_json.runin }}", "mdi:timer-sand", "diagnostic",  true);
  publishDiscovery("status","Stan czujnika",      nullptr,       "",         "{{ value_json.status }}","mdi:information-outline", "diagnostic", false);
  discoverySent = true;
}

static bool mqttConnect() {
  if (WiFi.status() != WL_CONNECTED) return false;

  Serial.printf("MQTT: laczenie z %s:%d ...\n", MQTT_HOST, (int)MQTT_PORT);
  bool ok;
  const char* user = MQTT_USER;
  if (user && user[0]) {
    ok = mqtt.connect(nodeId, MQTT_USER, MQTT_PASS, availTopic, 0, true, "offline");
  } else {
    ok = mqtt.connect(nodeId, nullptr, nullptr, availTopic, 0, true, "offline");
  }
  if (!ok) {
    Serial.printf("MQTT: nieudane (rc=%d)\n", mqtt.state());
    return false;
  }
  Serial.println("MQTT: polaczono.");
  mqtt.publish(availTopic, "online", true);        // retained
  sendDiscovery();
  publishNow = true;                               // pierwszy pomiar od razu
  return true;
}

void haBegin() {
  WiFi.mode(WIFI_STA);

  // STAŁY ID urządzenia z adresu MAC WiFi (CYW43) — ten sam przy każdym buildzie
  // i restarcie, więc Home Assistant NIE tworzy nowego urządzenia po każdej kompilacji.
  // (rp2040.getChipID() okazał się niestabilny między buildami na Pico W.)
  uint8_t mac[6] = {0};
  WiFi.macAddress(mac);
  snprintf(nodeId, sizeof(nodeId), "epaper_bme680_%02x%02x%02x", mac[3], mac[4], mac[5]);
  snprintf(availTopic, sizeof(availTopic), "%s/status", nodeId);
  snprintf(stateTopic, sizeof(stateTopic), "%s/state", nodeId);

  WiFi.setHostname(nodeId);
  WiFi.beginNoBlock(WIFI_SSID, WIFI_PASS);   // begin() blokuje do 30 s -> watchdog
  lastWifiTry = millis();
  lastMqttOk  = millis();

  wifiClient.setTimeout(4000);      // connect()/odczyt max 4 s (watchdog = 8 s)

  mqtt.setServer(MQTT_HOST, MQTT_PORT);
  mqtt.setBufferSize(640);          // discovery JSON > domyślne 256 B
  mqtt.setSocketTimeout(4);
  mqtt.setKeepAlive(60);   // > czas blokady pętli przy pełnym odświeżaniu ekranu (~15 s)

  Serial.printf("WiFi: laczenie z \"%s\" (host: %s)\n", WIFI_SSID, nodeId);
}

void haLoop() {
  uint32_t now = millis();

  if (WiFi.status() != WL_CONNECTED) {
    discoverySent = false;
    wifiPmSet = false;
    if (now - lastWifiTry >= 15000) {
      lastWifiTry = now;
      Serial.println("WiFi: brak polaczenia, ponawiam...");
      WiFi.beginNoBlock(WIFI_SSID, WIFI_PASS);   // nieblokująco (begin() trzyma do 30 s)
    }
  } else if (!wifiPmSet) {
    // arduino-pico w begin() WYŁĄCZA oszczędzanie energii radia (noLowPowerMode).
    // Przy wysyłce co 10 min i keepalive 60 s tryb agresywny zbija średni pobór
    // radia o kilkadziesiąt mA; opóźnienie odbioru pakietów nie ma tu znaczenia.
    WiFi.aggressiveLowPowerMode();
    wifiPmSet = true;
    Serial.println("WiFi: polaczono, wlaczono tryb oszczedzania energii radia");
  } else if (!mqtt.connected()) {
    if (now - lastMqttTry >= 5000) {
      lastMqttTry = now;
      rp2040.wdt_reset();
      if (mqttConnect()) lastMqttOk = millis();
    }
    if (now - lastMqttOk >= MQTT_DEAD_WIFI_RESET_MS && now - lastWifiTry >= MQTT_DEAD_WIFI_RESET_MS) {
      Serial.println("MQTT: od 3 min brak polaczenia mimo WiFi -> ponowne laczenie WiFi");
      mqtt.disconnect();
      WiFi.disconnect();
      lastWifiTry = now - 15000;   // haLoop od razu wywoła beginNoBlock()
    }
  } else {
    lastMqttOk = now;
    mqtt.loop();
  }

  // Restart po 30 min bez MQTT WYŁĄCZONY (zerowałby kalibrację BSEC).
  (void)MQTT_DEAD_REBOOT_MS;
}

void haSuspendForFlash() {
  if (mqtt.connected()) mqtt.disconnect();   // czyste rozłączenie (bez LWT "offline")
  WiFi.disconnect();
  discoverySent = false;
  lastWifiTry = millis() - 15000;            // reconnect od razu w następnym haLoop()
}

void haPublish(bool valid, const HaReadings& r) {
  if (!mqtt.connected()) return;
  uint32_t now = millis();
  if (!publishNow && now - lastPublish < HA_PUBLISH_PERIOD_MS) return;   // co 10 min
  if (!valid && !publishNow) return;   // błędny odczyt nie zużywa okna 10 min

  // UWAGA: arduino-pico (RP2040) nie obsluguje %f w snprintf/printf — float wychodzi
  // pusty. Budujemy JSON przez String(x, n), ktore dziala na tej platformie.
  String json;
  if (valid) {
    json  = "{\"temp\":"  + String(r.temp, 1);
    json += ",\"hum\":"   + String(r.hum, 0);
    json += ",\"pres\":"  + String(r.pres, 0);
    json += ",\"iaq\":"   + String(r.iaq, 0);
    json += ",\"acc\":"   + String((unsigned)r.acc);
    json += ",\"siaq\":"  + String(r.staticIaq, 0);
    json += ",\"co2\":"   + String(r.co2, 0);
    json += ",\"bvoc\":"  + String(r.bvoc, 2);
    json += ",\"rtemp\":" + String(r.rawTemp, 1);
    json += ",\"rhum\":"  + String(r.rawHum, 0);
    json += ",\"gas\":"   + String(r.gasOhm, 0);
    json += ",\"stab\":"  + String(r.stabStatus, 0);
    json += ",\"runin\":" + String(r.runInStatus, 0);
    json += ",\"gasp\":"  + String(r.gasPercentage, 1);
    json += ",\"status\":\"" + String(r.status ? r.status : "") + "\"}";
  } else {
    json = String("{\"status\":\"") + (r.status ? r.status : "blad odczytu") + "\"}";
  }

  bool ok = mqtt.publish(stateTopic, json.c_str(), false);
  if (ok && valid) { lastPublish = now; publishNow = false; }
  Serial.print("HA state -> "); Serial.print(ok ? "OK" : "BLAD");
  Serial.print("  ("); Serial.print(json.length()); Serial.println(" B)");
}

bool haConnected() {
  return WiFi.status() == WL_CONNECTED && mqtt.connected();
}
