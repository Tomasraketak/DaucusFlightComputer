// =====================================================================
//  Daucus — Fin Flutter Experiment Board Firmware
//
//  Target:   Seeed Studio XIAO RP2350 (arduino-pico core)
//  Hardware: hardware/experiment-12-24.enet
//
//  Sensors & Storage (all on SPI0, owned exclusively by Core 0):
//    - U1 ADS1220 #1 (24-bit ADC): CS=GPIO27 (D1), DRDY=GPIO5  (D3)
//        CH0: AIN1-AIN0 (D1 header), CH1: AIN2-AIN0 (D2), CH2: AIN3-AIN0 (D3)
//        AIN0 = AN0 (1.65V mid-rail via 330R/330R R3/R4 or D4 reference gauge)
//    - U2 ADS1220 #2 (24-bit ADC): CS=GPIO28 (D2), DRDY=GPIO0  (D6)
//        CH3: AIN1-AIN0 (AN4), optional CH4/CH5 (AN5/AN6)
//    - U4 W25Q64FVSSIQ (8 MB SPI NOR flash): CS=GPIO26 (D0)
//
//  Host interface:
//    - Core 1: I2C0 Slave (Wire, GPIO16 SDA / GPIO17 SCL, address 0x42)
//              controlled by Daucus_FC over uSup I1/I2 cable.
//    - Core 0: Direct USB CDC console for bench testing & high-speed
//              W25Q64 log download into Diagnostics/daucus_diag.py.
//
//  No external libraries required — pure Arduino / arduino-pico core.
// =====================================================================

#include <Arduino.h>
#include <SPI.h>
#include <Wire.h>
#include <pico/critical_section.h>

#include <math.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "daucus_protocol.h"
#include "daucus_usb_tx.h"

// Forward declarations for Arduino IDE auto-prototyping safety
struct ChanStats;

// =====================================================================
//  1. HARDWARE PINOUT (from hardware/experiment-12-24.enet)
// =====================================================================
static const uint8_t EXP_PIN_SPI_SCK   = 2;    // D8
static const uint8_t EXP_PIN_SPI_MOSI  = 3;    // D10
static const uint8_t EXP_PIN_SPI_MISO  = 4;    // D9

static const uint8_t EXP_PIN_FLASH_CS  = 26;   // D0 (U4 W25Q64 CS#)
static const uint8_t EXP_PIN_ADC1_CS   = 27;   // D1 (U1 ADS1220 #1 CS)
static const uint8_t EXP_PIN_ADC1_DRDY = 5;    // D3 (U1 ADS1220 #1 DRDY)
static const uint8_t EXP_PIN_ADC2_CS   = 28;   // D2 (U2 ADS1220 #2 CS)
static const uint8_t EXP_PIN_ADC2_DRDY = 0;    // D6 (U2 ADS1220 #2 DRDY)

static const uint8_t EXP_PIN_I2C_SDA   = 16;   // D14 (I2C0 / Wire Slave)
static const uint8_t EXP_PIN_I2C_SCL   = 17;   // D13 (I2C0 / Wire Slave)

static const float   EXP_VREF_UV       = 3300000.0f; // REFP0=+3V3, REFN0=GND

// =====================================================================
//  2. ADS1220 24-BIT ADC DRIVER (SPI_MODE1, 4 MHz)
// =====================================================================
static const uint8_t ADS_CMD_RESET  = 0x06;
static const uint8_t ADS_CMD_START  = 0x08;
static const uint8_t ADS_CMD_RDATA  = 0x10;
static const uint8_t ADS_CMD_RREG   = 0x20;
static const uint8_t ADS_CMD_WREG   = 0x40;

static SPISettings s_ads_spi(4000000, MSBFIRST, SPI_MODE1);

static const uint16_t ADS_GAIN_TABLE[8] = { 1, 2, 4, 8, 16, 32, 64, 128 };
// Turbo mode data rates (bits 7:5 of Reg 1 = 0..6, MODE bits 4:3 = 10 Turbo)
static const uint16_t ADS_TURBO_SPS[7]  = { 40, 90, 180, 350, 660, 1200, 2000 };

static uint8_t ads_read_reg(uint8_t cs, uint8_t reg)
{
    SPI.beginTransaction(s_ads_spi);
    digitalWrite(cs, LOW);
    SPI.transfer((uint8_t)(ADS_CMD_RREG | ((reg & 0x03u) << 2)));
    const uint8_t val = SPI.transfer(0x00);
    digitalWrite(cs, HIGH);
    SPI.endTransaction();
    return val;
}

static void ads_write_reg(uint8_t cs, uint8_t reg, uint8_t val)
{
    SPI.beginTransaction(s_ads_spi);
    digitalWrite(cs, LOW);
    SPI.transfer((uint8_t)(ADS_CMD_WREG | ((reg & 0x03u) << 2)));
    SPI.transfer(val);
    digitalWrite(cs, HIGH);
    SPI.endTransaction();
}

static void ads_cmd(uint8_t cs, uint8_t cmd)
{
    SPI.beginTransaction(s_ads_spi);
    digitalWrite(cs, LOW);
    SPI.transfer(cmd);
    digitalWrite(cs, HIGH);
    SPI.endTransaction();
}

static int32_t ads_read_data(uint8_t cs)
{
    SPI.beginTransaction(s_ads_spi);
    digitalWrite(cs, LOW);
    SPI.transfer(ADS_CMD_RDATA);
    const uint8_t b2 = SPI.transfer(0x00);
    const uint8_t b1 = SPI.transfer(0x00);
    const uint8_t b0 = SPI.transfer(0x00);
    digitalWrite(cs, HIGH);
    SPI.endTransaction();

    int32_t raw = ((int32_t)b2 << 16) | ((int32_t)b1 << 8) | (int32_t)b0;
    if (raw & 0x800000L) raw |= (int32_t)0xFF000000UL; // sign-extend 24-bit
    return raw;
}

static bool ads_begin(uint8_t cs, uint8_t drdy, uint8_t gain_code, uint8_t rate_code)
{
    pinMode(cs, OUTPUT);
    digitalWrite(cs, HIGH);
    pinMode(drdy, INPUT);

    ads_cmd(cs, ADS_CMD_RESET);
    delay(2);

    // Reg 1: DR[7:5] | MODE=10 (Turbo) | CM=0 (single-shot) | TS=0 | BCS=0
    const uint8_t r1 = (uint8_t)(((rate_code & 0x07u) << 5) | (0x02u << 3));
    // Reg 2: VREF=01 (external REFP0/REFN0 ratiometric +3V3/GND) | 50/60=00 | PSW=0 | IDAC=000
    const uint8_t r2 = 0x40u;
    // Reg 3: default 0x00 (DRDY only on DRDY pin)
    const uint8_t r3 = 0x00u;
    // Reg 0: MUX=0000 (AIN0-AIN1) | GAIN[3:1] | PGA_BYPASS=0
    const uint8_t r0 = (uint8_t)((gain_code & 0x07u) << 1);

    ads_write_reg(cs, 0, r0);
    ads_write_reg(cs, 1, r1);
    ads_write_reg(cs, 2, r2);
    ads_write_reg(cs, 3, r3);

    const uint8_t chk1 = ads_read_reg(cs, 1);
    const uint8_t chk2 = ads_read_reg(cs, 2);
    return (chk1 == r1 && chk2 == r2);
}

static void ads_start_mux(uint8_t cs, uint8_t mux_nibble, uint8_t gain_code)
{
    const uint8_t r0 = (uint8_t)(((mux_nibble & 0x0Fu) << 4) | ((gain_code & 0x07u) << 1));
    ads_write_reg(cs, 0, r0);
    ads_cmd(cs, ADS_CMD_START);
}

static bool ads_sample_diff_ain_minus_ain0(uint8_t cs, uint8_t drdy, uint8_t ain_idx,
                                           uint8_t gain_code, int32_t *out_uv)
{
    // ADS1220 MUX codes: 0x0 = AIN0-AIN1, 0x1 = AIN0-AIN2, 0x2 = AIN0-AIN3
    // Negating the raw code gives +(AINx - AIN0).
    if (ain_idx < 1 || ain_idx > 3) return false;
    const uint8_t mux = (uint8_t)(ain_idx - 1u);
    ads_start_mux(cs, mux, gain_code);

    const uint32_t t0 = micros();
    while (digitalRead(drdy) == HIGH) {
        if ((uint32_t)(micros() - t0) > 30000u) return false; // 30 ms timeout
    }
    const int32_t raw = -ads_read_data(cs);
    const float gain  = (float)ADS_GAIN_TABLE[gain_code & 0x07u];
    const float uv    = ((float)raw / 8388608.0f) * (EXP_VREF_UV / gain);
    *out_uv = (int32_t)lrintf(uv);
    return true;
}

// =====================================================================
//  3. W25Q64FVSSIQ (8 MB) SPI NOR FLASH LOGGER (SPI_MODE0, 16 MHz)
// =====================================================================
static const uint32_t W25_SIZE_BYTES  = 8UL * 1024UL * 1024UL;  // 8 MB
static const uint32_t W25_SECTOR_SIZE = 4096UL;
static const uint32_t W25_PAGE_SIZE   = 256UL;

static SPISettings s_flash_spi(16000000, MSBFIRST, SPI_MODE0);

static uint8_t w25_sr1(void)
{
    SPI.beginTransaction(s_flash_spi);
    digitalWrite(EXP_PIN_FLASH_CS, LOW);
    SPI.transfer(0x05);
    const uint8_t sr = SPI.transfer(0x00);
    digitalWrite(EXP_PIN_FLASH_CS, HIGH);
    SPI.endTransaction();
    return sr;
}

static inline bool w25_busy(void) { return (w25_sr1() & 0x01u) != 0; }

static void w25_wait(void)
{
    while (w25_busy()) delayMicroseconds(50);
}

static void w25_wren(void)
{
    SPI.beginTransaction(s_flash_spi);
    digitalWrite(EXP_PIN_FLASH_CS, LOW);
    SPI.transfer(0x06);
    digitalWrite(EXP_PIN_FLASH_CS, HIGH);
    SPI.endTransaction();
}

static void w25_cmd_addr(uint8_t cmd, uint32_t addr)
{
    SPI.transfer(cmd);
    SPI.transfer((uint8_t)(addr >> 16));
    SPI.transfer((uint8_t)(addr >> 8));
    SPI.transfer((uint8_t)addr);
}

static void w25_read(uint32_t addr, uint8_t *buf, uint32_t n)
{
    w25_wait();
    SPI.beginTransaction(s_flash_spi);
    digitalWrite(EXP_PIN_FLASH_CS, LOW);
    w25_cmd_addr(0x03, addr);
    SPI.transfer(nullptr, buf, n);
    digitalWrite(EXP_PIN_FLASH_CS, HIGH);
    SPI.endTransaction();
}

static void w25_page_prog(uint32_t addr, const uint8_t *buf, uint32_t n)
{
    w25_wait();
    w25_wren();
    SPI.beginTransaction(s_flash_spi);
    digitalWrite(EXP_PIN_FLASH_CS, LOW);
    w25_cmd_addr(0x02, addr);
    SPI.transfer(buf, nullptr, n);
    digitalWrite(EXP_PIN_FLASH_CS, HIGH);
    SPI.endTransaction();
}

static void w25_sector_erase(uint32_t addr)
{
    w25_wait();
    w25_wren();
    SPI.beginTransaction(s_flash_spi);
    digitalWrite(EXP_PIN_FLASH_CS, LOW);
    w25_cmd_addr(0x20, addr);
    digitalWrite(EXP_PIN_FLASH_CS, HIGH);
    SPI.endTransaction();
}

static void w25_chip_erase_start(void)
{
    w25_wait();
    w25_wren();
    SPI.beginTransaction(s_flash_spi);
    digitalWrite(EXP_PIN_FLASH_CS, LOW);
    SPI.transfer(0xC7);
    digitalWrite(EXP_PIN_FLASH_CS, HIGH);
    SPI.endTransaction();
}

static bool w25_begin(void)
{
    pinMode(EXP_PIN_FLASH_CS, OUTPUT);
    digitalWrite(EXP_PIN_FLASH_CS, HIGH);
    SPI.beginTransaction(s_flash_spi);
    digitalWrite(EXP_PIN_FLASH_CS, LOW);
    SPI.transfer(0x9F);
    const uint8_t mfr = SPI.transfer(0x00);
    const uint8_t typ = SPI.transfer(0x00);
    const uint8_t cap = SPI.transfer(0x00);
    digitalWrite(EXP_PIN_FLASH_CS, HIGH);
    SPI.endTransaction();
    (void)typ;
    return (mfr == 0xEF && cap >= 0x14 && cap <= 0x19); // Winbond W25Q16..W25Q256 (0x17 = W25Q64)
}

static uint32_t w25_find_append(void)
{
    uint8_t buf[16];
    w25_read(0, buf, sizeof(buf));
    bool empty = true;
    for (uint8_t i = 0; i < sizeof(buf); i++) if (buf[i] != 0xFF) empty = false;
    if (empty) return 0;

    uint32_t lo = 0;
    uint32_t hi = W25_SIZE_BYTES / W25_SECTOR_SIZE;
    while (hi - lo > 1u) {
        const uint32_t mid = (lo + hi) / 2u;
        w25_read(mid * W25_SECTOR_SIZE, buf, sizeof(buf));
        bool erased = true;
        for (uint8_t i = 0; i < sizeof(buf); i++) if (buf[i] != 0xFF) erased = false;
        if (erased) hi = mid;
        else        lo = mid;
    }
    return hi * W25_SECTOR_SIZE;
}

// =====================================================================
//  4. STATE & ONLINE FLUTTER ANALYSER
// =====================================================================
struct ChanStats {
    int32_t  tare_uv;
    float    dc_uv;
    float    sum_sq;
    uint32_t n_win;
    uint32_t win_start_us;
    uint32_t last_us;
    uint16_t zcross;
    int8_t   prev_sign;
    int32_t  last_uv;
    uint16_t rms_uv;
    uint16_t peak_uv;
    uint16_t freq_hz_x10;
};

static ChanStats s_ch[4];
static uint8_t   s_flags       = 0;
static uint8_t   s_gain_code   = 5;       // 32x PGA default (great for strain gauges!)
static uint8_t   s_rate_code   = 6;       // 2000 SPS Turbo mode
static uint8_t   s_ch_mask     = 0x07;    // CH0..CH2 on U1 active by default
static uint8_t   s_flt_state   = DAUCUS_ST_IDLE;
static uint16_t  s_sample_hz   = 0;
static uint16_t  s_rec_seq     = 0;
static uint32_t  s_write_addr  = 0;
static uint32_t  s_erased_addr = 0;
static uint32_t  s_samples_log = 0;
static bool      s_recording   = false;
static bool      s_erasing     = false;

// Records wait in RAM until the flash is ready, so a page program (~1 ms) or a
// sector erase (45..400 ms) never interrupts sampling. While Daucus is ARMED on
// the pad only the newest PRE records are kept: at ~600 sweeps/s the 8 MB flash
// would otherwise be full after ~9 minutes of waiting for the launch.
static const uint16_t RECS_PER_PAGE = W25_PAGE_SIZE / sizeof(daucus_exp_rec_t);  // 10
static const uint16_t RING_RECS     = 8192;    // 196 kB of RAM, ~13 s at 600 sweeps/s
static const uint16_t RING_PRE      = 2048;    // ~3.4 s from before liftoff
static daucus_exp_rec_t s_ring[RING_RECS];
static uint16_t  s_ring_tail   = 0;
static uint16_t  s_ring_n      = 0;
static uint32_t  s_blank_off   = 0;            // blank-check progress in the next sector
static uint32_t  s_last_sync_ms = 0;
static DaucusUsbTx s_usb;                      // all USB output goes through this ring

// USB dump state
static bool      s_dump_active = false;
static uint32_t  s_dump_addr   = 0;
static uint32_t  s_dump_end    = 0;

// Cross-core shared state (Core 0 <-> Core 1 I2C Slave)
static critical_section_t  s_cs;
static daucus_exp_status_t s_i2c_status;
static const uint8_t       CMD_Q_LEN = 8;
static daucus_exp_cmd_t    s_cmd_q[CMD_Q_LEN];      // START right after TARE must not be lost
static uint8_t             s_cmd_q_tail = 0;
static volatile uint8_t    s_cmd_q_n    = 0;
static volatile uint8_t    s_sync_state = DAUCUS_ST_IDLE;
static volatile bool       s_sync_new   = false;
static uint8_t             s_last_cmd_seq = 0;      // used in the I2C ISR only
static volatile bool       s_core0_ready  = false;

static void stats_reset_peaks(void)
{
    for (int i = 0; i < 4; i++) {
        s_ch[i].sum_sq       = 0.0f;
        s_ch[i].n_win        = 0;
        s_ch[i].zcross       = 0;
        s_ch[i].rms_uv       = 0;
        s_ch[i].peak_uv      = 0;
        s_ch[i].freq_hz_x10  = 0;
        s_ch[i].win_start_us = micros();
    }
}

static void stats_feed(int idx, int32_t raw_uv, uint32_t now_us)
{
    ChanStats &c = s_ch[idx];
    const int32_t val = raw_uv - c.tare_uv;
    c.last_uv = val;

    // Slow DC tracker (tau ~ 0.3 s) to isolate AC flutter oscillation
    const float dt_s = fminf((float)(uint32_t)(now_us - c.last_us) * 1e-6f, 0.1f);
    c.last_us = now_us;
    c.dc_uv += (dt_s / (0.3f + dt_s)) * ((float)val - c.dc_uv);
    const float ac = (float)val - c.dc_uv;
    const float abs_ac = fabsf(ac);

    if (abs_ac > (float)c.peak_uv)
        c.peak_uv = (abs_ac > 65535.0f) ? 65535u : (uint16_t)lrintf(abs_ac);

    c.sum_sq += ac * ac;
    c.n_win++;

    // Zero-crossing hysteresis (ignore noise below 25 uV)
    if (ac > 25.0f && c.prev_sign <= 0) {
        if (c.prev_sign < 0) c.zcross++;
        c.prev_sign = 1;
    } else if (ac < -25.0f && c.prev_sign >= 0) {
        c.prev_sign = -1;
    }

    const uint32_t dt_us = (uint32_t)(now_us - c.win_start_us);
    if (dt_us >= 250000u && c.n_win > 0) {
        const float rms = sqrtf(c.sum_sq / (float)c.n_win);
        c.rms_uv = (rms > 65535.0f) ? 65535u : (uint16_t)lrintf(rms);
        const float f_hz = ((float)c.zcross * 1e6f) / (float)dt_us;
        c.freq_hz_x10 = (c.rms_uv > 20u) ? (uint16_t)lrintf(fminf(6500.0f, f_hz * 10.0f)) : 0u;
        c.sum_sq       = 0.0f;
        c.n_win        = 0;
        c.zcross       = 0;
        c.win_start_us = now_us;
    }
}

static void do_tare(void)
{
    int64_t acc[4] = { 0, 0, 0, 0 };
    int     cnt[4] = { 0, 0, 0, 0 };
    const int N = 32;
    for (int k = 0; k < N; k++) {
        for (int ch = 0; ch < 3; ch++) {
            int32_t uv = 0;
            if ((s_flags & DAUCUS_EXP_FL_ADC1_OK) &&
                ads_sample_diff_ain_minus_ain0(EXP_PIN_ADC1_CS, EXP_PIN_ADC1_DRDY, (uint8_t)(ch + 1), s_gain_code, &uv))
            {
                acc[ch] += uv;
                cnt[ch]++;
            }
        }
        if (s_flags & DAUCUS_EXP_FL_ADC2_OK) {
            int32_t uv = 0;
            if (ads_sample_diff_ain_minus_ain0(EXP_PIN_ADC2_CS, EXP_PIN_ADC2_DRDY, 1, s_gain_code, &uv)) {
                acc[3] += uv;
                cnt[3]++;
            }
        }
    }
    for (int i = 0; i < 4; i++) {
        if (cnt[i] > 0) s_ch[i].tare_uv = (int32_t)(acc[i] / cnt[i]);
        s_ch[i].dc_uv   = 0.0f;
    }
    stats_reset_peaks();
    s_flags |= DAUCUS_EXP_FL_TARED;
}

static inline bool on_pad(void)
{
    // Without a heartbeat we cannot learn about the liftoff, so write everything
    return s_flt_state == DAUCUS_ST_ARMED && (uint32_t)(millis() - s_last_sync_ms) < 2000u;
}

static void ring_push(const daucus_exp_rec_t *r)
{
    const uint16_t limit = on_pad() ? RING_PRE : RING_RECS;
    while (s_ring_n >= limit) {               // forget the oldest record
        s_ring_tail = (uint16_t)((s_ring_tail + 1u) % RING_RECS);
        s_ring_n--;
    }
    s_ring[(s_ring_tail + s_ring_n) % RING_RECS] = *r;
    s_ring_n++;
}

/**
 * Advance flash writing by at most one short SPI transaction. Returns false
 * when there is nothing (more) to do. `drain` also writes a partial last page.
 */
static bool flash_step(bool drain)
{
    if (!(s_flags & DAUCUS_EXP_FL_FLASH_OK) || s_ring_n == 0) return false;
    if (s_ring_n < RECS_PER_PAGE && !drain) return false;
    if (s_write_addr + W25_PAGE_SIZE > W25_SIZE_BYTES) {
        s_flags |= DAUCUS_EXP_FL_FULL;
        s_flags &= (uint8_t)~DAUCUS_EXP_FL_RECORDING;
        s_recording = false;
        s_ring_n    = 0;
        return false;
    }
    if (w25_busy()) return true;

    uint8_t page[W25_PAGE_SIZE];
    const uint32_t sect = s_write_addr & ~(W25_SECTOR_SIZE - 1u);
    if (sect >= s_erased_addr) {
        // Unknown sector (after power-up): erase it only if it is not blank
        w25_read(sect + s_blank_off, page, W25_PAGE_SIZE);
        for (uint32_t i = 0; i < W25_PAGE_SIZE; i++) {
            if (page[i] != 0xFF) {
                w25_sector_erase(sect);
                s_blank_off   = 0;
                s_erased_addr = sect + W25_SECTOR_SIZE;
                return true;
            }
        }
        s_blank_off += W25_PAGE_SIZE;
        if (s_blank_off >= W25_SECTOR_SIZE) {
            s_blank_off   = 0;
            s_erased_addr = sect + W25_SECTOR_SIZE;
        }
        return true;
    }

    memset(page, 0xFF, sizeof(page));         // unused tail stays 0xFF
    uint16_t k = 0;
    while (k < RECS_PER_PAGE && s_ring_n > 0) {
        memcpy(page + k * sizeof(daucus_exp_rec_t), &s_ring[s_ring_tail], sizeof(daucus_exp_rec_t));
        s_ring_tail = (uint16_t)((s_ring_tail + 1u) % RING_RECS);
        s_ring_n--;
        k++;
    }
    w25_page_prog(s_write_addr, page, W25_PAGE_SIZE);
    s_write_addr  += W25_PAGE_SIZE;
    s_samples_log += k;
    return true;
}

static void publish_i2c_status(void)
{
    daucus_exp_status_t st;
    memset(&st, 0, sizeof(st));
    st.flags          = s_flags;
    st.gain_code      = s_gain_code;
    st.rate_code      = s_rate_code;
    st.ch_mask        = s_ch_mask;
    st.sample_hz      = s_sample_hz;
    st.samples_logged = s_samples_log;
    st.flash_used_kb  = (uint16_t)(s_write_addr / 1024u);
    st.flash_total_kb = (uint16_t)(W25_SIZE_BYTES / 1024u);
    for (int i = 0; i < 3; i++) {
        st.ch_uv[i]       = s_ch[i].last_uv;
        st.rms_uv[i]      = s_ch[i].rms_uv;
        st.peak_uv[i]     = s_ch[i].peak_uv;
        st.freq_hz_x10[i] = s_ch[i].freq_hz_x10;
    }
    daucus_exp_status_seal(&st);

    critical_section_enter_blocking(&s_cs);
    s_i2c_status = st;
    critical_section_exit(&s_cs);
}

static void apply_command(uint8_t cmd, uint8_t arg0, uint8_t arg1)
{
    switch ((daucus_exp_cmd_id_t)cmd) {
    case DAUCUS_EXP_CMD_START:
        if (!s_erasing && (s_flags & DAUCUS_EXP_FL_FLASH_OK) && !(s_flags & DAUCUS_EXP_FL_FULL)) {
            if (s_recording) break;            // repeated START must not drop data
            s_dump_active = false;             // recording has priority over USB download
            stats_reset_peaks();
            s_ring_n    = 0;
            s_recording = true;
            s_flags |= DAUCUS_EXP_FL_RECORDING;
        }
        break;
    case DAUCUS_EXP_CMD_STOP:
        if (s_recording) {
            while (flash_step(true)) tight_loop_contents();
            s_recording = false;
            s_flags &= (uint8_t)~DAUCUS_EXP_FL_RECORDING;
        }
        break;
    case DAUCUS_EXP_CMD_TARE:
        do_tare();
        break;
    case DAUCUS_EXP_CMD_CONFIG:
        s_gain_code = arg0 & 0x07u;
        s_rate_code = arg1 & 0x07u;
        if (s_rate_code > 6u) s_rate_code = 6u;
        if ((arg1 >> 4) != 0) s_ch_mask = (uint8_t)(arg1 >> 4);
        if (s_flags & DAUCUS_EXP_FL_ADC1_OK)
            ads_begin(EXP_PIN_ADC1_CS, EXP_PIN_ADC1_DRDY, s_gain_code, s_rate_code);
        if (s_flags & DAUCUS_EXP_FL_ADC2_OK)
            ads_begin(EXP_PIN_ADC2_CS, EXP_PIN_ADC2_DRDY, s_gain_code, s_rate_code);
        break;
    case DAUCUS_EXP_CMD_ERASE:
        if (!s_recording && (s_flags & DAUCUS_EXP_FL_FLASH_OK)) {
            w25_chip_erase_start();
            s_erasing     = true;
            s_write_addr  = 0;
            s_erased_addr = W25_SIZE_BYTES;
            s_samples_log = 0;
            s_ring_n      = 0;
            s_blank_off   = 0;
            s_flags &= (uint8_t)~DAUCUS_EXP_FL_FULL;
            s_flags |= DAUCUS_EXP_FL_ERASING;
        }
        break;
    default:
        break;
    }
}

// =====================================================================
//  5. DIRECT USB CLI (for bench testing & 8 MB W25Q64 log download)
// =====================================================================
static void usb_handle_cmd(char *line)
{
    while (*line == ' ' || *line == '\t') line++;
    char *cmd = strtok(line, " \t\r\n");
    char *a1  = strtok(nullptr, " \t\r\n");
    char *a2  = strtok(nullptr, " \t\r\n");
    char *a3  = strtok(nullptr, " \t\r\n");
    if (!cmd) return;

    if (!strcmp(cmd, "PING")) {
        s_usb.printf("OK PONG Experiment_Flutter fw=%d\n", DAUCUS_FW_VERSION);
    } else if (!strcmp(cmd, "START")) {
        apply_command(DAUCUS_EXP_CMD_START, 0, 0);
        s_usb.println("OK START");
    } else if (!strcmp(cmd, "STOP")) {
        apply_command(DAUCUS_EXP_CMD_STOP, 0, 0);
        s_usb.println("OK STOP");
    } else if (!strcmp(cmd, "TARE")) {
        apply_command(DAUCUS_EXP_CMD_TARE, 0, 0);
        s_usb.println("OK TARE");
    } else if (!strcmp(cmd, "CFG") && a1 && a2) {
        const uint8_t g = (uint8_t)atoi(a1);
        const uint8_t r = (uint8_t)atoi(a2);
        const uint8_t m = a3 ? (uint8_t)atoi(a3) : s_ch_mask;
        apply_command(DAUCUS_EXP_CMD_CONFIG, g, (uint8_t)((r & 0x0Fu) | ((m & 0x0Fu) << 4)));
        s_usb.printf("OK CFG gain=%u rate=%u mask=%u\n", (unsigned)s_gain_code, (unsigned)s_rate_code, (unsigned)s_ch_mask);
    } else if (!strcmp(cmd, "ERASE")) {
        if (s_recording) s_usb.println("ERR stop recording first");
        else { apply_command(DAUCUS_EXP_CMD_ERASE, 0, 0); s_usb.println("OK ERASE started"); }
    } else if (!strcmp(cmd, "DUMP")) {
        if (s_recording || s_erasing) { s_usb.println("ERR busy"); return; }
        s_dump_addr   = 0;
        s_dump_end    = s_write_addr;
        s_dump_active = true;
        s_usb.printf("EXPDUMP BEGIN %lu\n", (unsigned long)(s_dump_end / W25_PAGE_SIZE));
    } else if (!strcmp(cmd, "DUMPSTOP")) {
        s_dump_active = false;
        s_usb.println("EXPDUMP ABORT");
    } else {
        s_usb.printf("ERR unknown '%s'\n", cmd);
    }
}

static void usb_service(uint32_t now_ms)
{
    static char buf[96];
    static uint8_t n = 0;
    while (Serial.available()) {
        const char c = (char)Serial.read();
        if (c == '\r' || c == '\n') {
            if (n > 0) { buf[n] = '\0'; usb_handle_cmd(buf); n = 0; }
        } else if (n < sizeof(buf) - 1u) {
            buf[n++] = c;
        } else {
            n = 0;
        }
    }

    s_usb.service();

    if (s_dump_active && Serial) {
        static const char hx[] = "0123456789abcdef";
        if (s_dump_addr >= s_dump_end) {
            s_dump_active = false;
            s_usb.println("EXPDUMP END");
            return;
        }
        if (s_usb.room() > 2048u) {
            uint8_t pg[W25_PAGE_SIZE];
            w25_read(s_dump_addr, pg, W25_PAGE_SIZE);
            char line[W25_PAGE_SIZE * 2 + 8];
            int k = 0;
            line[k++] = 'X';
            line[k++] = ' ';
            for (uint32_t i = 0; i < W25_PAGE_SIZE; i++) {
                line[k++] = hx[pg[i] >> 4];
                line[k++] = hx[pg[i] & 0x0F];
            }
            line[k++] = '\n';
            s_usb.write((const uint8_t *)line, (size_t)k);
            s_dump_addr += W25_PAGE_SIZE;
        }
        return;
    }

    static uint32_t last_ms = 0;
    if (Serial && (uint32_t)(now_ms - last_ms) >= 100u && s_usb.room() > 2048u) {
        last_ms = now_ms;
        s_usb.printf(
            "E {\"t\":%lu,\"ok\":1,\"fl\":%u,\"g\":%u,\"r\":%u,\"cm\":%u,\"hz\":%u,"
            "\"n\":%lu,\"kb\":[%u,%u],"
            "\"uv\":[%ld,%ld,%ld],\"rms\":[%u,%u,%u],\"pk\":[%u,%u,%u],\"f\":[%.1f,%.1f,%.1f]}\n",
            (unsigned long)now_ms, (unsigned)s_flags, (unsigned)s_gain_code, (unsigned)s_rate_code,
            (unsigned)s_ch_mask, (unsigned)s_sample_hz, (unsigned long)s_samples_log,
            (unsigned)(s_write_addr / 1024u), (unsigned)(W25_SIZE_BYTES / 1024u),
            (long)s_ch[0].last_uv, (long)s_ch[1].last_uv, (long)s_ch[2].last_uv,
            (unsigned)s_ch[0].rms_uv, (unsigned)s_ch[1].rms_uv, (unsigned)s_ch[2].rms_uv,
            (unsigned)s_ch[0].peak_uv, (unsigned)s_ch[1].peak_uv, (unsigned)s_ch[2].peak_uv,
            (double)(s_ch[0].freq_hz_x10 * 0.1f),
            (double)(s_ch[1].freq_hz_x10 * 0.1f),
            (double)(s_ch[2].freq_hz_x10 * 0.1f));
    }
}

// =====================================================================
//  6. CORE 0 — SETUP & HIGH-SPEED ACQUISITION LOOP
// =====================================================================
void setup()
{
    Serial.begin(115200);
    critical_section_init(&s_cs);

    SPI.setSCK(EXP_PIN_SPI_SCK);
    SPI.setMOSI(EXP_PIN_SPI_MOSI);
    SPI.setMISO(EXP_PIN_SPI_MISO);
    SPI.begin();

    // Deselect all SPI0 slaves before probing
    pinMode(EXP_PIN_FLASH_CS, OUTPUT); digitalWrite(EXP_PIN_FLASH_CS, HIGH);
    pinMode(EXP_PIN_ADC1_CS, OUTPUT);  digitalWrite(EXP_PIN_ADC1_CS, HIGH);
    pinMode(EXP_PIN_ADC2_CS, OUTPUT);  digitalWrite(EXP_PIN_ADC2_CS, HIGH);

    if (w25_begin()) {
        s_flags |= DAUCUS_EXP_FL_FLASH_OK;
        s_write_addr  = w25_find_append();
        s_erased_addr = s_write_addr;
        s_samples_log = (s_write_addr / W25_PAGE_SIZE) * (W25_PAGE_SIZE / sizeof(daucus_exp_rec_t));
    }

    if (ads_begin(EXP_PIN_ADC1_CS, EXP_PIN_ADC1_DRDY, s_gain_code, s_rate_code))
        s_flags |= DAUCUS_EXP_FL_ADC1_OK;
    if (ads_begin(EXP_PIN_ADC2_CS, EXP_PIN_ADC2_DRDY, s_gain_code, s_rate_code))
        s_flags |= DAUCUS_EXP_FL_ADC2_OK;

    if (s_flags & (DAUCUS_EXP_FL_ADC1_OK | DAUCUS_EXP_FL_ADC2_OK)) {
        do_tare();
    }

    publish_i2c_status();
    s_core0_ready = true;
}

void loop()
{
    static uint32_t hz_t0 = 0;
    static uint32_t hz_n  = 0;
    const uint32_t now_ms = millis();

    // 1. Check pending command from Daucus over I2C (Core 1)
    if (s_sync_new) {
        s_sync_new     = false;
        s_flt_state    = s_sync_state;
        s_last_sync_ms = now_ms;
    }
    while (s_cmd_q_n > 0) {
        daucus_exp_cmd_t cmd;
        critical_section_enter_blocking(&s_cs);
        cmd = s_cmd_q[s_cmd_q_tail];
        s_cmd_q_tail = (uint8_t)((s_cmd_q_tail + 1u) % CMD_Q_LEN);
        s_cmd_q_n = (uint8_t)(s_cmd_q_n - 1u);
        critical_section_exit(&s_cs);
        apply_command(cmd.cmd, cmd.arg0, cmd.arg1);
    }

    // 2. Check ongoing W25Q64 chip erase
    if (s_erasing) {
        if (!w25_busy()) {
            s_erasing = false;
            s_flags &= (uint8_t)~DAUCUS_EXP_FL_ERASING;
        }
        publish_i2c_status();
        usb_service(now_ms);
        delay(5);
        return;
    }

    // 3. Acquire one sweep across active ADS1220 strain gauge channels
    if (!s_dump_active && (s_flags & (DAUCUS_EXP_FL_ADC1_OK | DAUCUS_EXP_FL_ADC2_OK))) {
        const uint32_t t_us = micros();
        daucus_exp_rec_t rec;
        rec.magic        = DAUCUS_EXP_REC_MAGIC;
        rec.flight_state = s_flt_state;
        rec.seq          = s_rec_seq++;
        rec.t_us         = t_us;
        for (int i = 0; i < 4; i++) rec.ch_uv[i] = 0;

        for (int ch = 0; ch < 3; ch++) {
            if ((s_ch_mask & (1u << ch)) && (s_flags & DAUCUS_EXP_FL_ADC1_OK)) {
                int32_t uv = 0;
                if (ads_sample_diff_ain_minus_ain0(EXP_PIN_ADC1_CS, EXP_PIN_ADC1_DRDY, (uint8_t)(ch + 1), s_gain_code, &uv)) {
                    stats_feed(ch, uv, t_us);
                    rec.ch_uv[ch] = s_ch[ch].last_uv;
                }
            }
        }
        if ((s_ch_mask & (1u << 3)) && (s_flags & DAUCUS_EXP_FL_ADC2_OK)) {
            int32_t uv = 0;
            if (ads_sample_diff_ain_minus_ain0(EXP_PIN_ADC2_CS, EXP_PIN_ADC2_DRDY, 1, s_gain_code, &uv)) {
                stats_feed(3, uv, t_us);
                rec.ch_uv[3] = s_ch[3].last_uv;
            }
        }

        if (s_recording) ring_push(&rec);

        hz_n++;
        if ((uint32_t)(now_ms - hz_t0) >= 500u) {
            s_sample_hz = (uint16_t)((hz_n * 1000u) / (uint32_t)(now_ms - hz_t0));
            hz_n  = 0;
            hz_t0 = now_ms;
        }
    }

    if (s_recording && !on_pad()) (void)flash_step(false);

    // 4. Refresh I2C status snapshot at ~40 Hz & handle USB CLI
    static uint32_t last_pub_ms = 0;
    if ((uint32_t)(now_ms - last_pub_ms) >= 25u) {
        last_pub_ms = now_ms;
        publish_i2c_status();
    }
    usb_service(now_ms);
}

// =====================================================================
//  7. CORE 1 — I2C0 SLAVE (Address 0x42, GPIO16 SDA / GPIO17 SCL)
// =====================================================================
static void exp_on_receive(int n)
{
    uint8_t buf[sizeof(daucus_exp_cmd_t)];
    int k = 0;
    while (Wire.available() && k < (int)sizeof(buf)) buf[k++] = (uint8_t)Wire.read();
    while (Wire.available()) (void)Wire.read();
    (void)n;

    if (k == (int)sizeof(daucus_exp_cmd_t)) {
        daucus_exp_cmd_t c;
        memcpy(&c, buf, sizeof(c));
        if (daucus_exp_cmd_valid(&c)) {
            critical_section_enter_blocking(&s_cs);
            s_sync_state = c.flight_state;
            s_sync_new   = true;
            // SYNC repeats the last used number, so a rebooted Daucus (numbers
            // starting from 1 again) is not mistaken for a duplicate command.
            if (c.cmd != DAUCUS_EXP_CMD_SYNC && c.seq != s_last_cmd_seq && s_cmd_q_n < CMD_Q_LEN) {
                s_cmd_q[(s_cmd_q_tail + s_cmd_q_n) % CMD_Q_LEN] = c;
                s_cmd_q_n = (uint8_t)(s_cmd_q_n + 1u);
            }
            s_last_cmd_seq = c.seq;
            critical_section_exit(&s_cs);
        }
    }
}

static void exp_on_request(void)
{
    daucus_exp_status_t snap;
    critical_section_enter_blocking(&s_cs);
    snap = s_i2c_status;
    critical_section_exit(&s_cs);

    const uint8_t *p = (const uint8_t *)&snap;
    for (size_t i = 0; i < sizeof(snap); i++) {
        if (Wire.write(p[i]) != 1) break;
    }
}

void setup1()
{
    while (!s_core0_ready) tight_loop_contents();

    Wire.setSDA(EXP_PIN_I2C_SDA);
    Wire.setSCL(EXP_PIN_I2C_SCL);
    Wire.begin(DAUCUS_EXP_I2C_ADDR);
    Wire.onReceive(exp_on_receive);
    Wire.onRequest(exp_on_request);
}

void loop1()
{
    // I2C slave is interrupt-driven on Core 1; sleep politely
    delay(10);
}
