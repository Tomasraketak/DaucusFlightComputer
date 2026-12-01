# Daucus Flight Computer

Jednoduchá a spolehlivá avionika pro malou raketu postavená na **Seeed Studio XIAO RP2350**, senzorovém modulu **Voltino TriSensePro** (ICM-42688-P + BMP580 + AK09918C), **GPS LK76** a rádiu **LoRa Ra-02 (433 MHz)**, doplněná o volitelnou **I2C experimentální desku** pro měření flutteru křidélek pomocí tenzometrů a 24bitových ADC **ADS1220**.

---

## Co systém umí

- **Přesná navigace a určení polohy (`Daucus_FC`):**
  - 15stavová inerciální navigace **TriSenseINSLIB** (orientace, světové zrychlení, magnetický model WMM) + **3osý Kalmanův filtr** v lokálním souřadném systému rampy (ENU).
  - Fúze barometru BMP580 (50 Hz, teplotně kompenzovaný), IMU (1 kHz FIFO → 200 Hz epochy), magnetometru AK09918C a **GPS LK76** (automaticky přepnuto na 115200 baud / 5 Hz, kompenzace zpoždění).
- **Vypouštění padáku v apogeu pomocí serva:**
  - Vícekriteriální detektor apogea: pokles výšky pod maximum + vertikální rychlost `vz` + blokování během hoření motoru (`> 2.5 g`) + záložní časovač.
  - Ovládání primárního serva na `GPIO9` (kanál 1 konektoru `SR1_5V1`, volitelně `GPIO7`).
- **Kontinuální LoRa telemetrie (433 MHz, Ra-02 / SX1278):**
  - 60bajtový binární paket s CRC-16 odesílaný z druhého jádra (Core 1) — **5 Hz za letu**, **2 Hz na zemi / po přistání** (GPS vyhledávací maják).
  - Obsahuje polohu ENU, GPS souřadnice, výšku, max. výšku, rychlost, orientaci (kvaternion), stav padáku i živé hodnoty flutteru z experimentální desky.
- **Záznam do interní flash XIAO RP2350 (`LittleFS`):**
  - 50 Hz letový záznam (72 B / vzorek → > 4,5 minuty při 1 MB FS oddílu) a trvalé uložení parametrů/kalibrace (`/params.bin`).
- **Volitelná experimentální deska (`Experiment_Flutter`, I2C adresa `0x42`):**
  - Může a nemusí být připojená — Daucus ji automaticky detekuje po I2C (konektor `I2C` uSup). Při odpojení letí Daucus zcela normálně bez chyby.
  - Měří 3 (až 6) tenzometrických kanálů diferenciálně proti střední referenci `AN0` (`AVDD/2`) přes **2× ADS1220** (24 bit, Turbo 2000 SPS, PGA až 128×).
  - Vysokorychlostní záznam ukládá do vlastní **8 MB W25Q64** SPI flash, v reálném čase počítá AC RMS, špičku a dominantní frekvenci flutteru a posílá je Daucusu pro LoRa i diagnostiku.
- **Diagnostický a telemetrický software (`Diagnostics/daucus_diag.py`):**
  - Stejný styl jako u projektu Daidalos (PyQt6, tmavé téma VoltinoLabs): 3D model rakety s indikací padáku, náklonový terč, 2D mapa rampy, živé grafy, bezpečný TEST režim pro serva, záložka pro experiment (flutter), průvodce kalibrací IMU/rampy, stahování letů z flash, editor parametrů i `--demo` režim bez hardwaru.

---

## Struktura repozitáře

```
DaucusFlightComputer/
├── hardware/
│   ├── Daucus-12-01.enet        # Netlist letového počítače Daucus
│   ├── experiment-12-01.enet    # Netlist experimentální desky (flutter)
│   └── PINOUT.md                # Kompletní tabulka zapojení obou desek
├── common/                      # Sdílené hlavičky (Kalman, protokol, parametry)
├── Daucus_FC/                   # Firmware hlavního letového počítače (XIAO RP2350)
├── Experiment_Flutter/          # Firmware experimentální desky (XIAO RP2350, I2C 0x42)
├── Ground_Receiver/             # LoRa 433 MHz pozemní přijímač (Pico 2 / XIAO RP2350)
├── Diagnostics/                 # PyQt6 diagnostický a pozemní software
│   ├── daucus_diag.py
│   ├── daucus_widgets.py
│   ├── calib_fit.py
│   └── requirements.txt
├── tools/
│   ├── setup_arduino.sh         # Instalace arduino-cli, jádra rp2040 a knihoven
│   ├── arduino_build.sh         # Reálná kompilace všech sketchů
│   └── daucus_log.py            # CLI dekodér binárních logů do CSV
└── test/                        # C++ a Python unit testy + kontrola sync hlaviček
```

---

## Nahrání firmwaru v Arduino IDE

1. Nainstalujte jádro **Raspberry Pi Pico/RP2040/RP2350** od Earle Philhowera (`https://github.com/earlephilhower/arduino-pico/releases/download/global/package_rp2040_index.json`).
2. Nainstalujte knihovny:
   - z Library Manageru: **LoRa** (Sandeep Mistry), **Adafruit NeoPixel**
   - z GitHubu (ZIP): [Voltino_TriSense_Library](https://github.com/Tomasraketak/Voltino_TriSense_Library) (≥ 1.7.1) a [TriSenseINSLIB](https://github.com/Tomasraketak/TriSenseINSLIB)
3. **Pro `Daucus_FC/Daucus_FC.ino`:**
   - Deska: `Seeed XIAO RP2350`
   - **DŮLEŽITÉ:** `Tools → Flash Size → 2MB (Sketch: 1MB, FS: 1MB)` (bez FS oddílu se nespustí LittleFS pro ukládání letů a parametrů!).
4. **Pro `Experiment_Flutter/Experiment_Flutter.ino`:**
   - Deska: `Seeed XIAO RP2350` (nepotřebuje žádné externí knihovny).
5. **Pro `Ground_Receiver/Ground_Receiver.ino`:**
   - Pro pozemní stanici z Daidala: `Raspberry Pi Pico 2` (`RECEIVER_BOARD_DAUCUS 0`).
   - Pro druhou desku Daucus jako přijímač: `Seeed XIAO RP2350` a nastavte `#define RECEIVER_BOARD_DAUCUS 1`.

---

## Spuštění diagnostického softwaru

```bash
pip install -r Diagnostics/requirements.txt

# Připojení k Daucusu, pozemnímu LoRa přijímači nebo experimentální desce:
python Diagnostics/daucus_diag.py

# Vyzkoušení bez hardwaru (simulovaný let + simulovaný flutter křidélek):
python Diagnostics/daucus_diag.py --demo
```

Aplikace po připojení automaticky rozpozná připojenou desku (`Daucus_FC`, `Ground_Receiver` nebo `Experiment_Flutter`).

---

## Ověření z příkazové řádky (Linux / CI)

```bash
make -C test check          # host C++ testy (Kalman, apogeum, CRC) + sync hlaviček + Python testy
./tools/setup_arduino.sh    # jednorázová instalace arduino-cli + rp2040 + knihoven
./tools/arduino_build.sh    # kompilace všech 5 konfigurací firmwaru
```
