# Daucus Flight Computer & Flutter Experiment — Pinout a zapojení

Zapsáno podle netlistů [`Daucus-12-24.enet`](Daucus-12-24.enet) a [`experiment-12-24.enet`](experiment-12-24.enet). Shodu pinů ve firmwaru s netlisty hlídá [`tools/check_pinout.py`](../tools/check_pinout.py) (součást `make -C test check`).

---

## 1. Hlavní letový počítač — Daucus (`Daucus-12-24.enet`)

- **MCU:** Seeed Studio XIAO RP2350 (`U30`), 2 MB interní QSPI flash (LittleFS pro letové záznamy a parametry)
- **Napájení:** 1S LiPo přes konektor `1S+1` a vypínač `SW1` (`1S+` → `U30.BAT`, `SR1_5V1`, `RGB`, `C3` 470 µF); 3.3 V z regulátoru XIAO RP2350 (`3V3`)

### Mapa pinů XIAO RP2350 (`U30`)

| XIAO pin | RP2350 GPIO | Net | Připojená periferie | Poznámka |
|---|---|---|---|---|
| D0 | `GPIO26` | `GPIO26` | `TRH1`, `TRH2` (+ `R5` 10 kΩ pull-down) | Trhací pojistka / breakwire (zasunuto = `HIGH`, vytaženo = `LOW`) |
| D1 | `GPIO27` | `GPIO27` | `BUZZER1` (FUET-1230, 4 kHz přes `R4` 200 Ω) | Pasivní piezo bzučák; sdíleno s `SR1_5V1` kanál 4 |
| D2 | `GPIO28` | `GPIO28` | `RGB` (SK6812 přes `R3` 200 Ω) | Stavová RGB LED; sdíleno s `SR1_5V1` kanál 3 |
| D3 | `GPIO5` | `GPIO5` | `U28` Voltino TriSensePro `CS` | SPI0 Chip Select (ICM-42688-P) |
| D4 | `GPIO6` | `GPIO6` | `LORA1` Ra-02 `DIO0` | LoRa SX1278 přerušení / TX-RX done |
| D5 | `GPIO7` | `GPIO7` | `SR1_5V1` kanál 2 (piny 4–6) | **Servo 2** (pomocné / záložní padák; vypouští zároveň s kanálem 1 podle `srv.aux_lock_us` / `srv.aux_deploy_us`), dedikovaný pin |
| D6 | `GPIO0` | `GPIO0` | `GPS.3`, `uGPS.3` | **UART0 TX (`Serial1`)** → GPS LK76 RX |
| D7 | `GPIO1` | `GPIO1` | `GPS.2`, `uGPS.4` | **UART0 RX (`Serial1`)** ← GPS LK76 TX |
| D8 | `GPIO2` | `SCK` | `U28` TriSensePro `SCK` | SPI0 SCK (dedikováno pro IMU) |
| D9 | `GPIO4` | `MISO` | `U28` TriSensePro `MISO` | SPI0 MISO (dedikováno pro IMU) |
| D10 | `GPIO3` | `MOSI` | `U28` TriSensePro `MOSI` | SPI0 MOSI (dedikováno pro IMU) |
| D11 | `GPIO21` | `GPIO21` | `LORA1` Ra-02 `RESET` | LoRa SX1278 Reset |
| D12 | `GPIO20` | `GPIO20` | `LORA1` Ra-02 `NSS` | LoRa SX1278 Chip Select |
| D13 | `GPIO17` | `SCL` | `U28` TriSensePro `SCL`, 2× `I2C` uSup (`R2` 10 kΩ) | **I2C0 SCL (`Wire`)** — BMP580, AK09918C, Experiment board |
| D14 | `GPIO16` | `SDA` | `U28` TriSensePro `SDA`, 2× `I2C` uSup (`R1` 10 kΩ) | **I2C0 SDA (`Wire`)** — BMP580, AK09918C, Experiment board |
| D15 | `GPIO11` | `MOSI2` | `LORA1` Ra-02 `MOSI` | SPI1 MOSI (dedikováno pro LoRa) |
| D16 | `GPIO12` | `MISO2` | `LORA1` Ra-02 `MISO` | SPI1 MISO (dedikováno pro LoRa) |
| D17 | `GPIO10` | `SCK2` | `LORA1` Ra-02 `SCK` | SPI1 SCK (dedikováno pro LoRa) |
| D18 | `GPIO9` | `GPIO9` | `SR1_5V1` kanál 1 (piny 1–3) | **Servo 1 (primární vypouštění padáku)**, dedikovaný pin |

### GPS konektory

| Pin | `GPS` (2,54 mm, spodní strana) | `uGPS` (uSup) |
|---|---|---|
| 1 | `GND` | `GND` |
| 2 | `GPIO1` — RX Daucusu ← **TX GPS** | `+3V3` |
| 3 | `GPIO0` — TX Daucusu → **RX GPS** | `GPIO0` — TX Daucusu → **RX GPS** |
| 4 | nezapojeno | `GPIO1` — RX Daucusu ← **TX GPS** |
| 5 | `+3V3` | — |

> Potisk desky u konektoru `GPS` (`3V – 0 1 GND`) uvádí čísla GPIO a odpovídá netlistu `12-24`. Netlist `12-01` měl piny 2 a 3 prohozené — pokud máte desku vyrobenou podle něj, řiďte se jejím potiskem, ne touto tabulkou.

### Sběrnice I2C0 (`Wire`, 400 kHz, GPIO16 SDA / GPIO17 SCL)

| Adresa | Zařízení | Umístění |
|---|---|---|
| `0x46` / `0x47` | BMP580 barometr | Voltino TriSensePro (`U28`) |
| `0x0C` | AK09918C magnetometr | Voltino TriSensePro (`U28`) |
| `0x42` | Flutter Experiment Board (volitelné) | Připojeno přes uSup `I2C` konektor |

> **Poznámka k `SR1_5V1` (klasická raketa vs. TVC raketa):** Konektor má 4 třípinové kanály (`GND`, `1S+`, `SIG`):
> - **Klasická raketa (`tvc.enable = 0`):** Kanál 1 (`GPIO9`) = padákové servo, kanál 2 (`GPIO7`) = pomocné servo, RGB (`GPIO28`) i bzučák (`GPIO27`) jsou plně aktivní.
> - **TVC raketa (`tvc.enable = 1`):** Kanál 1 (`GPIO9`) = **TVC X**, kanál 2 (`GPIO7`) = **TVC Y**. Padákové servo se automaticky přesouvá na `srv.pin` — výchozí **kanál 3 (`GPIO28`)** (vypne SK6812 RGB, bzučák zůstává funkční), případně **kanál 4 (`GPIO27`)** (vypne bzučák, RGB zůstává funkční), nebo `srv.pin = 0` bez padákového serva (např. výmet motoru — pak fungují RGB i bzučák).

---

## 2. Experimentální deska — Flutter křidélek (`experiment-12-24.enet`)

- **MCU:** Seeed Studio XIAO RP2350 (`U3`)
- **I2C Slave adresa:** `0x42` (přes uSup konektory `I1` / `I2`, propojeno přímo s `I2C` na Daucusu)
- **Napájení:** Buď přes uSup kabel (`+3V3` / `GND`), nebo přes `D8` (`1S+` → `U3.BAT`). **Pozor:** Při napájení z uSup nepřipojujte současně samostatnou baterii `D8` ani USB bez odpojení kabelu!

### Mapa pinů XIAO RP2350 (`U3`)

| XIAO pin | RP2350 GPIO | Net | Připojená periferie | Poznámka |
|---|---|---|---|---|
| D0 | `GPIO26` | `GPIO26` | `U4` W25Q64FVSSIQ `CS#` | 8 MB SPI NOR flash pro vysokorychlostní záznam tenzometrů |
| D1 | `GPIO27` | `GPIO27` | `U1` ADS1220 #1 `CS` | 24-bit ADC #1 Chip Select |
| D2 | `GPIO28` | `GPIO28` | `U2` ADS1220 #2 `CS` | 24-bit ADC #2 Chip Select |
| D3 | `GPIO5` | `GPIO5` | `U1` ADS1220 #1 `DRDY` | Data Ready z ADC #1 (aktivní LOW) |
| D6 | `GPIO0` | `GPIO0` | `U2` ADS1220 #2 `DRDY` | Data Ready z ADC #2 (aktivní LOW) |
| D8 | `GPIO2` | `SCK` | `U1`, `U2`, `U4` `SCLK` | SPI0 SCK (sdíleno: ADS1220 MODE1 / W25Q64 MODE0) |
| D9 | `GPIO4` | `MISO` | `U1`, `U2`, `U4` `MISO/DO` | SPI0 MISO |
| D10 | `GPIO3` | `MOSI` | `U1`, `U2`, `U4` `MOSI/DI` | SPI0 MOSI |
| D13 | `GPIO17` | `SCL` | `I1.4`, `I2.4` (`R2` 10 kΩ) | I2C0 Slave SCL (`Wire`, adresa `0x42`) |
| D14 | `GPIO16` | `SDA` | `I1.3`, `I2.3` (`R1` 10 kΩ) | I2C0 Slave SDA (`Wire`, adresa `0x42`) |

### Analogové kanály tenzometrů (`U1` & `U2` ADS1220)

Oba převodníky ADS1220 mají ratiometrickou referenci `REFP0 = +3V3`, `REFN0 = GND` a interní hodiny (`CLK = GND`). Uzel `AN0` je děličem `R3`/`R4` (330 Ω / 330 Ω) nastaven na `AVDD/2 = 1.65 V` (případně lze na konektor `D4` připojit referenční půlmůstek). Dělič 330 Ω + 330 Ω odebírá trvale 5 mA z `+3V3`.

| Kanál | ADC | Diferenciální vstup | Konektor / síť | Popis |
|---|---|---|---|---|
| CH0 | `U1` (ADS1220 #1) | `AIN1 − AIN0` | `D1` (`+3V3`, `AN1`, `GND`) | Tenzometr 1 (křidélko 1) |
| CH1 | `U1` (ADS1220 #1) | `AIN2 − AIN0` | `D2` (`+3V3`, `AN2`, `GND`) | Tenzometr 2 (křidélko 2) |
| CH2 | `U1` (ADS1220 #1) | `AIN3 − AIN0` | `D3` (`+3V3`, `AN3`, `GND`) | Tenzometr 3 (křidélko 3) |
| CH3 | `U2` (ADS1220 #2) | `AIN1 − AIN0` | `AN4` | Volitelný kanál 4 |
| CH4 | `U2` (ADS1220 #2) | `AIN2 − AIN0` | `AN5` (`R5` 330 Ω na GND) | Volitelný kanál 5 |
| CH5 | `U2` (ADS1220 #2) | `AIN3 − AIN0` | `AN6` (`R6` 330 Ω na GND) | Volitelný kanál 6 |
