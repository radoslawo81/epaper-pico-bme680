// Szablon danych dostępowych. Skopiuj do src/secrets.h i wypełnij.
// src/secrets.h jest w .gitignore — nie trafia do repozytorium.
#pragma once

// ----- WiFi (Pico W: tylko 2.4 GHz) -----
#define WIFI_SSID     "twoja-siec"
#define WIFI_PASS     "haslo-wifi"

// ----- Broker MQTT (np. Mosquitto w Home Assistant) -----
#define MQTT_HOST     "192.168.x.x"
#define MQTT_PORT     1883
#define MQTT_USER     "uzytkownik-mqtt"   // "" = bez logowania
#define MQTT_PASS     "haslo-mqtt"

// ----- Nazwa urządzenia widoczna w Home Assistant -----
#define HA_DEVICE_NAME "ePaper BME680 (Pico W)"
