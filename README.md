# epaper-pico — BME680 + ePaper 2.66" na Raspberry Pi Pico W

Port projektu **epaper-bme680** (ESP8266) na **Raspberry Pi Pico W (RP2040)**.

**Powód portu:** na ESP8266 BSEC + WiFi + bufor 3-kolorowego ekranu nie mieściły się
w pamięci. Pico W (264 kB RAM, 2 MB flash) ma zapas, więc BSEC spokojnie wchodzi.

Logika bez zmian względem ESP8266: Bosch **BSEC** liczy prawdziwe IAQ 0–500 (+ CO2-eq,
b-VOC-eq, kalibracja 0–3), komplet wyjść leci do Home Assistant przez MQTT
(auto-discovery), ekran pokazuje siatkę 2×2 i dwa mini-wykresy.

## Sprzęt i piny

Domyślny wariant w kodzie: **moduł Waveshare Pico-ePaper-2.66 (HAT)** — Pico W wtykasz
od spodu, piny ekranu są narzucone przez HAT (magistrala **SPI1**). Czujnik BME680
na osobnej magistrali **I2C0**, więc nie ma kolizji.

### ePaper (Pico-ePaper-2.66 HAT → SPI1)

| ePaper | Pico W (GPIO) |
|--------|---------------|
| DC     | GP8  |
| CS     | GP9  |
| CLK    | GP10 (SPI1 SCK) |
| DIN    | GP11 (SPI1 TX)  |
| RST    | GP12 |
| BUSY   | GP13 |

### BME680 (→ I2C0)

| BME680 | Pico W | Pin fizyczny |
|--------|--------|--------------|
| SDA    | GP4    | pin 6  |
| SCL    | GP5    | pin 7  |
| VCC    | 3V3(OUT) | pin 36 |
| GND    | GND    | np. pin 3 |

Adres BME680: **0x76** (kod próbuje 0x76 i 0x77).

### Wariant B: panel lutowany/ręcznie (piny dowolne)

Jeśli **nie** używasz HAT, tylko panel podpięty przewodami, zmień w `src/main.cpp`
definicje na SPI0 i dostosuj `SPI1` → `SPI`:

```
#define EPD_SCK  18   // SPI0
#define EPD_MOSI 19
#define EPD_CS   17
#define EPD_DC   20
#define EPD_RST  21
#define EPD_BUSY 22
#define EPD_MISO 16
```
oraz w `setup()` zamień `SPI1` na `SPI` (SPI0 to domyślna magistrala). BME680 zostaje
na GP4/GP5.

## Budowanie (VS Code + PlatformIO, lokalnie na Macu)

> Chmura **nie** kompiluje (rejestr PlatformIO blokowany przez sieć) — build i upload
> robisz u siebie, wyniki/monitor wklejasz tutaj.

1. Skopiuj `src/secrets.h` i uzupełnij hasło MQTT + SSID/hasło WiFi (**2.4 GHz** — Pico W
   nie łączy się z 5 GHz).
2. Env `pico_w` (domyślny) = główny program. Upload: trzymasz BOOTSEL przy pierwszym
   podłączeniu albo PlatformIO sam zresetuje przez USB.
3. Monitor: 115200.
4. Diagnostyka czujnika bez ekranu: env `i2cscan` (skan I2C + CHIP_ID BME680).

## Dwa miejsca o których warto wiedzieć (ryzyko portu)

Tego nie dało się sprawdzić w chmurze — zweryfikujemy na Twoim buildzie:

1. **Blob BSEC `cortex-m0plus`.** BSEC to zamknięta biblioteka Bosch z prekompilowanym
   `libalgobsec.a` per architektura. RP2040 to Cortex-M0+, więc w `platformio.ini`
   linkujemy ręcznie `src/cortex-m0plus` (`-L.../cortex-m0plus -lalgobsec`), bo PlatformIO
   nie wybiera tego katalogu automatycznie. Gdyby linker krzyknął
   `cannot find -lalgobsec` — sprawdź dokładną nazwę env w ścieżce
   `.pio/libdeps/<env>/BSEC Software Library/src/cortex-m0plus` i popraw `-L`.
2. **Ekran na SPI1.** GxEPD2 domyślnie używa SPI0; mówimy mu o SPI1 przez
   `display.epd2.selectSPI(SPI1, ...)` + `SPI1.setSCK/ setTX/ setRX`. Jeśli ekran zostanie
   pusty, wklej monitor — najpewniej detal konfiguracji SPI1.

## Home Assistant

Broker Mosquitto `***.***.***.***:1883`, user `********`. Encje jak w wersji ESP8266
(Temp/Wilg/Ciśn./IAQ/Static IAQ/CO2/bVOC/gaz + diagnostyczne). Nazwa urządzenia w HA:
`ePaper BME680 (Pico W)` — inna niż ESP8266, żeby nie myliły się, gdyby oba działały.
