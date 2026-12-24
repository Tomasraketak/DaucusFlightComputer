# Daucus Flight Computer

Jednoduchá a spolehlivá avionika pro malou raketu postavená na **Seeed Studio XIAO RP2350**, senzorovém modulu **Voltino TriSensePro** (ICM-42688-P + BMP580 + AK09918C), **GPS LK76** a rádiu **LoRa Ra-02 (433 MHz)**, doplněná o volitelnou **I2C experimentální desku** pro měření flutteru křidélek pomocí tenzometrů a 24bitových ADC **ADS1220**.

| Daucus (Main) | Experiment (flutter) |
|---|---|
| ![Daucus Main](hardware/renders/Main_angle.jpg) | ![Experiment](hardware/renders/Exp_angle.jpg) |

---

## Co systém umí

- **Přesná navigace a určení polohy (`Daucus_FC`):**
  - 15stavová inerciální navigace **TriSenseINSLIB** (orientace, světové zrychlení, magnetický model WMM) + **3osý Kalmanův filtr** v lokálním souřadném systému rampy (ENU).
  - Fúze barometru BMP580 (50 Hz, teplotně kompenzovaný), IMU (1 kHz FIFO → 200 Hz epochy), magnetometru AK09918C a **GPS LK76** (automaticky přepnuto na 115200 baud / 5 Hz, kompenzace zpoždění).
- **Vypouštění padáku v apogeu pomocí serva:**
  - Vícekriteriální detektor apogea: pokles výšky pod maximum + vertikální rychlost `vz` + blokování během hoření motoru (`> 2.5 g`) + záložní časovač.
  - Ovládání primárního serva na `GPIO9` (kanál 1 konektoru `SR1_5V1`). V klasickém režimu se současně ovládá i pomocné servo na `GPIO7` (kanál 2, `srv.aux_lock_us` / `srv.aux_deploy_us`).
  - Bez funkčního IMU a barometru nelze ARMovat; při výpadku IMU za letu navigace pokračuje jen z barometru.
- **Kontinuální LoRa telemetrie (433 MHz, Ra-02 / SX1278):**
  - 64bajtový binární paket s CRC-16 odesílaný z druhého jádra (Core 1) — **5 Hz za letu**, **2 Hz na zemi / po přistání** (GPS vyhledávací maják).
  - Obsahuje polohu ENU, GPS souřadnice, výšku, max. výšku, rychlost, orientaci (kvaternion), stav padáku i živé hodnoty flutteru z experimentální desky.
- **Záznam do interní flash XIAO RP2350 (`LittleFS`):**
  - 50 Hz letový záznam (76 B / vzorek → přibližně 4,5 minuty při 1 MB FS oddílu; zapisuje se od startu, posledních ~4 s před ním drží RAM, takže čekání na rampě paměť nespotřebuje) a trvalé uložení parametrů/kalibrace (`/params.bin`).
- **Volitelná experimentální deska (`Experiment_Flutter`, I2C adresa `0x42`):**
  - Může a nemusí být připojená — Daucus ji automaticky detekuje po I2C (konektor `I2C` uSup). Při odpojení letí Daucus zcela normálně bez chyby.
  - Měří 3 (až 6) tenzometrických kanálů diferenciálně proti střední referenci `AN0` (`AVDD/2`) přes **2× ADS1220** (24 bit, Turbo 2000 SPS, PGA až 128×).
  - Vysokorychlostní záznam ukládá do vlastní **8 MB W25Q64** SPI flash, v reálném čase počítá AC RMS, špičku a dominantní frekvenci flutteru a posílá je Daucusu pro LoRa i diagnostiku.
- **Režim TVC rakety (`tvc.enable = 1`, 200 Hz PID):**
  - 2osý PID regulátor náklonu bez gimbal locku ([`common/daucus_tvc.h`](common/daucus_tvc.h)) využívající matici orientace z TriSenseINS a úhlovou rychlost z gyra (derivace na měření + anti-windup + blokace po vyhoření motoru s vycentrováním trysky).
  - Na konektoru `SR1_5V1` ovládá **GPIO9 = TVC X**, **GPIO7 = TVC Y** a padákové servo se automaticky přesouvá na `srv.pin` (`GPIO28` kanál 3 s vypnutím RGB, `GPIO27` kanál 4 s vypnutím bzučáku, nebo `0` bez padákového serva).
  - V diagnostickém programu je integrovaný **PC fyzikální TVC simulátor a automatický optimalizátor PID** (`Diagnostics/tvc_sim.py` — záložka **TVC & PID Simulátor**): po zadání hmotnosti (mokrá/suchá), MMOI, COM, CP, polohy trysky, motoru (předvolby nebo import `.eng` z OpenRocket/ThrustCurve) a dynamiky serva spočítá ideální robustní `Kp, Ki, Kd` pro ±25 % tahu, vykreslí grafy odezvy a jedním kliknutím je nahraje do flash Daucusu.
- **Diagnostický a telemetrický software (`Diagnostics/daucus_diag.py`):**
  - Stejný styl jako u projektu Daidalos (PyQt6, tmavé téma VoltinoLabs): 3D model rakety s živou TVC tryskou a indikací padáku, náklonový terč, 2D mapa rampy, živé grafy, bezpečný TEST režim pro serva a kruhový test TVC, záložka **TVC & PID Simulátor**, záložka pro experiment (flutter), průvodce kalibrací IMU/rampy, stahování letů z flash, editor parametrů i `--demo` režim bez hardwaru.

---

## Struktura repozitáře

```
DaucusFlightComputer/
├── hardware/
│   ├── Daucus-12-24.enet        # Netlist letového počítače Daucus
│   ├── experiment-12-24.enet    # Netlist experimentální desky (flutter)
│   ├── renders/                 # Rendery obou desek (shora, zdola, šikmo)
│   ├── 3d/                      # Zazipované STEP sestavy desek + modely modulů
│   └── PINOUT.md                # Kompletní tabulka zapojení obou desek (vč. TVC)
├── common/                      # Sdílené hlavičky (Kalman, TVC PID, protokol, parametry, NMEA, USB buffer)
├── Daucus_FC/                   # Firmware hlavního letového počítače (XIAO RP2350)
├── Experiment_Flutter/          # Firmware experimentální desky (XIAO RP2350, I2C 0x42)
├── Ground_Receiver/             # LoRa 433 MHz pozemní přijímač (Pico 2 / XIAO RP2350)
├── Diagnostics/                 # PyQt6 diagnostický software + TVC simulátor
│   ├── daucus_diag.py
│   ├── daucus_widgets.py
│   ├── diag_tvc.py
│   ├── tvc_sim.py
│   ├── calib_fit.py
│   └── requirements.txt
├── tools/
│   ├── setup_arduino.sh         # Instalace arduino-cli, jádra rp2040 a knihoven
│   ├── arduino_build.sh         # Reálná kompilace všech sketchů
│   ├── check_pinout.py          # Kontrola pinů firmwaru proti netlistům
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
make -C test check          # host C++ testy (Kalman, apogeum, CRC, NMEA) + sync hlaviček + kontrola pinoutu + Python testy
./tools/setup_arduino.sh    # jednorázová instalace arduino-cli + rp2040 + knihoven
./tools/arduino_build.sh    # kompilace všech 5 konfigurací firmwaru
```
