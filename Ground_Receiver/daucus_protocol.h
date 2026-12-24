// =====================================================================
//  Daucus Flight Computer — Shared Wire, LoRa, I2C Experiment & Log Protocol
//
//  Shared by:
//    - Daucus_FC           (Seeed XIAO RP2350)
//    - Experiment_Flutter  (Seeed XIAO RP2350, optional I2C slave 0x42)
//    - Ground_Receiver     (Pico 2 / XIAO RP2350 LoRa receiver)
//    - Diagnostics / tools (Python decoder)
//
//  No Arduino dependency so host unit tests compile it directly.
// =====================================================================
#ifndef DAUCUS_PROTOCOL_H
#define DAUCUS_PROTOCOL_H

#include <stdint.h>
#include <stddef.h>
#include <string.h>

#ifdef __cplusplus
#define DAUCUS_STATIC_ASSERT(cond, msg) static_assert(cond, msg)
#else
#define DAUCUS_STATIC_ASSERT(cond, msg) _Static_assert(cond, msg)
#endif

// Firmware version: major * 100 + minor (120 = v1.20)
#define DAUCUS_FW_VERSION       120

// Default LoRa radio configuration (Ra-02 / SX1278 433 MHz)
#define DAUCUS_LORA_FREQ_HZ     433000000UL
#define DAUCUS_LORA_SF          7
#define DAUCUS_LORA_BW_HZ       250000UL
#define DAUCUS_LORA_CR4         5       // 4/5
#define DAUCUS_LORA_PREAMBLE    8
#define DAUCUS_LORA_TX_DBM      17      // Ra-02 rated max 18 dBm

// Experiment board I2C slave address (on Daucus Wire I2C0 GPIO16/17)
#define DAUCUS_EXP_I2C_ADDR     0x42

// ---------------------------------------------------------------------
//  CRC-16/CCITT-FALSE (poly 0x1021, init 0xFFFF)
// ---------------------------------------------------------------------
static inline uint16_t daucus_crc16(const void *data, size_t len)
{
    const uint8_t *p = (const uint8_t *)data;
    uint16_t crc = 0xFFFFu;
    for (size_t i = 0; i < len; i++) {
        crc ^= (uint16_t)p[i] << 8;
        for (uint8_t b = 0; b < 8; b++) {
            if (crc & 0x8000u) crc = (uint16_t)((crc << 1) ^ 0x1021u);
            else               crc = (uint16_t)(crc << 1);
        }
    }
    return crc;
}

// ---------------------------------------------------------------------
//  Flight states
// ---------------------------------------------------------------------
typedef enum {
    DAUCUS_ST_BOOT    = 0,
    DAUCUS_ST_IDLE    = 1,
    DAUCUS_ST_ARMED   = 2,
    DAUCUS_ST_ASCENT  = 3,
    DAUCUS_ST_APOGEE  = 4,
    DAUCUS_ST_DESCENT = 5,
    DAUCUS_ST_LANDED  = 6,
    DAUCUS_ST_TEST    = 7,
    DAUCUS_ST_ERROR   = 8
} daucus_state_t;

// Status flags (uint16_t)
#define DAUCUS_FL_IMU_OK        (1u << 0)
#define DAUCUS_FL_BARO_OK       (1u << 1)
#define DAUCUS_FL_MAG_OK        (1u << 2)
#define DAUCUS_FL_GPS_FIX       (1u << 3)
#define DAUCUS_FL_INS_FULL      (1u << 4)
#define DAUCUS_FL_LORA_OK       (1u << 5)
#define DAUCUS_FL_FLASH_OK      (1u << 6)
#define DAUCUS_FL_LOGGING       (1u << 7)
#define DAUCUS_FL_EXP_OK        (1u << 8)
#define DAUCUS_FL_EXP_REC       (1u << 9)
#define DAUCUS_FL_CHUTE_DEP     (1u << 10)
#define DAUCUS_FL_TRH_IN        (1u << 11)
#define DAUCUS_FL_PAD_REF       (1u << 12)
#define DAUCUS_FL_APOGEE_TO     (1u << 13)  // apogee triggered by backup timer
#define DAUCUS_FL_TVC_EN        (1u << 14)  // TVC mode enabled in parameters
#define DAUCUS_FL_TVC_ACT       (1u << 15)  // TVC actively steering nozzle

// ---------------------------------------------------------------------
//  1. LoRa Telemetry Downlink Packet (64 bytes packed)
//
//  Transmitted continuously (5 Hz in flight, 2 Hz on ground / recovery).
//  Quaternion packed as smallest-3 (qx, qy, qz * 32767 with w >= 0).
// ---------------------------------------------------------------------
#define DAUCUS_TLM_MAGIC0       0xDCu
#define DAUCUS_TLM_MAGIC1       0xA2u

#pragma pack(push, 1)
typedef struct {
    uint8_t  magic0;          // 0xDC
    uint8_t  magic1;          // 0xA2
    uint16_t seq;             // packet counter
    uint32_t t_ms;            // uptime ms (or flight ms when in flight)
    uint8_t  state;           // daucus_state_t
    uint8_t  gps_sats;        // satellites in use
    uint16_t flags;           // DAUCUS_FL_*
    int32_t  lat_1e7;         // WGS84 deg * 1e7
    int32_t  lon_1e7;         // WGS84 deg * 1e7
    int16_t  px_dm;           // pad-ENU East  (0.1 m, +-3276 m)
    int16_t  py_dm;           // pad-ENU North (0.1 m, +-3276 m)
    int32_t  alt_cm;          // height above pad (cm)
    int32_t  max_alt_cm;      // peak altitude (cm)
    int16_t  vx_cms;          // East velocity (cm/s)
    int16_t  vy_cms;          // North velocity (cm/s)
    int16_t  vz_cms;          // Up velocity (cm/s)
    int16_t  qx;              // body->pad quat x * 32767 (w >= 0)
    int16_t  qy;              // body->pad quat y * 32767
    int16_t  qz;              // body->pad quat z * 32767
    int16_t  accel_mg;        // specific force magnitude (milli-g)
    int16_t  temp_c_x10;      // baro temperature (0.1 C)
    uint32_t pressure_pa;     // baro pressure (Pa)
    uint16_t exp_rms_uv;      // max flutter AC RMS across active ch (uV, sat 65535)
    uint16_t exp_freq_x10;    // dominant flutter freq on peak ch (0.1 Hz)
    uint8_t  exp_flags;       // DAUCUS_EXP_FL_*
    uint8_t  gps_hdop_x10;    // HDOP * 10
    int16_t  tvc_x_ddeg;      // TVC X command (0.1 deg)
    int16_t  tvc_y_ddeg;      // TVC Y command (0.1 deg)
    uint16_t crc16;           // CRC-16 over bytes [0 .. sizeof-3]
} daucus_tlm_t;
#pragma pack(pop)
DAUCUS_STATIC_ASSERT(sizeof(daucus_tlm_t) == 64, "daucus_tlm_t size mismatch");

static inline void daucus_tlm_seal(daucus_tlm_t *p)
{
    p->magic0 = DAUCUS_TLM_MAGIC0;
    p->magic1 = DAUCUS_TLM_MAGIC1;
    p->crc16  = daucus_crc16(p, sizeof(daucus_tlm_t) - 2u);
}

static inline int daucus_tlm_valid(const daucus_tlm_t *p)
{
    if (p->magic0 != DAUCUS_TLM_MAGIC0 || p->magic1 != DAUCUS_TLM_MAGIC1) return 0;
    return daucus_crc16(p, sizeof(daucus_tlm_t) - 2u) == p->crc16;
}

// ---------------------------------------------------------------------
//  2. XIAO RP2350 LittleFS Flight Log Record (76 bytes packed)
//
//  Logged at 50 Hz during flight from 4 s before liftoff (3.8 kB/s -> >4.2 min in 1 MB LittleFS).
// ---------------------------------------------------------------------
#define DAUCUS_LOG_MAGIC        0xD2u

#pragma pack(push, 1)
typedef struct {
    uint8_t  magic;           // 0xD2
    uint8_t  state;           // daucus_state_t
    uint16_t flags;           // DAUCUS_FL_*
    uint32_t t_ms;            // board millis()
    float    px, py, pz;      // pad-ENU position (m)
    float    vx, vy, vz;      // pad-ENU velocity (m/s)
    float    ax, ay, az;      // world-frame gravity-free accel (m/s^2)
    int16_t  qx, qy, qz;      // attitude quaternion * 32767 (w >= 0)
    int16_t  temp_c_x10;      // 0.1 C
    int32_t  lat_1e7;         // GPS lat * 1e7
    int32_t  lon_1e7;         // GPS lon * 1e7
    uint32_t pressure_pa;     // BMP580 pressure (Pa)
    uint16_t exp_rms_uv;      // flutter RMS (uV)
    uint16_t exp_freq_x10;    // flutter freq (0.1 Hz)
    uint8_t  gps_sats;        // GPS sats
    uint8_t  servo_deployed;  // 0 = locked, 1 = deployed
    int16_t  tvc_x_ddeg;      // TVC X command (0.1 deg)
    int16_t  tvc_y_ddeg;      // TVC Y command (0.1 deg)
    uint16_t crc16;           // CRC-16 over bytes [0..73]
} daucus_log_rec_t;
#pragma pack(pop)
DAUCUS_STATIC_ASSERT(sizeof(daucus_log_rec_t) == 76, "daucus_log_rec_t must be 76 bytes");

static inline void daucus_log_seal(daucus_log_rec_t *r)
{
    r->magic = DAUCUS_LOG_MAGIC;
    r->crc16 = daucus_crc16(r, sizeof(daucus_log_rec_t) - 2u);
}

static inline int daucus_log_valid(const daucus_log_rec_t *r)
{
    if (r->magic != DAUCUS_LOG_MAGIC) return 0;
    return daucus_crc16(r, sizeof(daucus_log_rec_t) - 2u) == r->crc16;
}

// ---------------------------------------------------------------------
//  3. I2C Protocol: Daucus (Master) <-> Experiment_Flutter (Slave 0x42)
// ---------------------------------------------------------------------
#define DAUCUS_EXP_CMD_MAGIC    0xE1u
#define DAUCUS_EXP_ST_MAGIC     0xE2u
#define DAUCUS_EXP_PROTO_VER    1u

typedef enum {
    DAUCUS_EXP_CMD_SYNC   = 0,  // heartbeat: update flight_state & t_flight_ms
    DAUCUS_EXP_CMD_START  = 1,  // start high-speed recording to W25Q64
    DAUCUS_EXP_CMD_STOP   = 2,  // stop recording & flush buffer
    DAUCUS_EXP_CMD_TARE   = 3,  // capture strain-gauge zero offsets
    DAUCUS_EXP_CMD_CONFIG = 4,  // arg0 = gain_code (0..7 -> 1..128), arg1 = rate_code (0..6) | (ch_mask << 4)
    DAUCUS_EXP_CMD_ERASE  = 5   // erase W25Q64 log (only when not recording)
} daucus_exp_cmd_id_t;

// Experiment status flags (uint8_t)
#define DAUCUS_EXP_FL_ADC1_OK   (1u << 0)
#define DAUCUS_EXP_FL_ADC2_OK   (1u << 1)
#define DAUCUS_EXP_FL_FLASH_OK  (1u << 2)
#define DAUCUS_EXP_FL_RECORDING (1u << 3)
#define DAUCUS_EXP_FL_TARED     (1u << 4)
#define DAUCUS_EXP_FL_FULL      (1u << 5)
#define DAUCUS_EXP_FL_ERASING   (1u << 6)
#define DAUCUS_EXP_FL_ERR       (1u << 7)

#pragma pack(push, 1)
typedef struct {
    uint8_t  magic;           // 0xE1
    uint8_t  cmd;             // daucus_exp_cmd_id_t
    uint8_t  flight_state;    // daucus_state_t
    uint8_t  arg0;            // command parameter 0
    uint8_t  arg1;            // command parameter 1
    uint8_t  seq;             // increments on new command
    uint32_t t_flight_ms;     // Daucus clock / flight ms
    uint16_t crc16;           // CRC-16 over bytes [0..9]
} daucus_exp_cmd_t;
#pragma pack(pop)
DAUCUS_STATIC_ASSERT(sizeof(daucus_exp_cmd_t) == 12, "daucus_exp_cmd_t size mismatch");

#pragma pack(push, 1)
typedef struct {
    uint8_t  magic;           // 0xE2
    uint8_t  ver;             // DAUCUS_EXP_PROTO_VER
    uint8_t  flags;           // DAUCUS_EXP_FL_*
    uint8_t  gain_code;       // ADS1220 gain code 0..7 (1,2,4,8,16,32,64,128)
    uint8_t  rate_code;       // ADS1220 DR code 0..6 (Turbo: 40..2000 SPS)
    uint8_t  ch_mask;         // active channels bitmask (bits 0..5)
    uint16_t sample_hz;       // achieved per-channel sample rate (Hz)
    uint32_t samples_logged;  // total records stored in W25Q64
    uint16_t flash_used_kb;   // KB written to W25Q64
    uint16_t flash_total_kb;  // 8192 for W25Q64
    int32_t  ch_uv[3];        // live tared strain gauge differential uV (CH0..CH2)
    uint16_t rms_uv[3];       // AC RMS uV over recent window (flutter amplitude)
    uint16_t peak_uv[3];      // peak AC |uV| since start/tare
    uint16_t freq_hz_x10[3];  // estimated dominant frequency * 10 Hz
    uint16_t crc16;           // CRC-16 over bytes [0..45]
} daucus_exp_status_t;
#pragma pack(pop)
DAUCUS_STATIC_ASSERT(sizeof(daucus_exp_status_t) == 48, "daucus_exp_status_t size mismatch");

static inline void daucus_exp_cmd_seal(daucus_exp_cmd_t *c)
{
    c->magic = DAUCUS_EXP_CMD_MAGIC;
    c->crc16 = daucus_crc16(c, sizeof(daucus_exp_cmd_t) - 2u);
}

static inline int daucus_exp_cmd_valid(const daucus_exp_cmd_t *c)
{
    if (c->magic != DAUCUS_EXP_CMD_MAGIC) return 0;
    return daucus_crc16(c, sizeof(daucus_exp_cmd_t) - 2u) == c->crc16;
}

static inline void daucus_exp_status_seal(daucus_exp_status_t *s)
{
    s->magic = DAUCUS_EXP_ST_MAGIC;
    s->ver   = DAUCUS_EXP_PROTO_VER;
    s->crc16 = daucus_crc16(s, sizeof(daucus_exp_status_t) - 2u);
}

static inline int daucus_exp_status_valid(const daucus_exp_status_t *s)
{
    if (s->magic != DAUCUS_EXP_ST_MAGIC || s->ver != DAUCUS_EXP_PROTO_VER) return 0;
    return daucus_crc16(s, sizeof(daucus_exp_status_t) - 2u) == s->crc16;
}

// ---------------------------------------------------------------------
//  4. Experiment Board W25Q64 High-Speed Flutter Log Record (24 bytes)
// ---------------------------------------------------------------------
#define DAUCUS_EXP_REC_MAGIC    0xF1u

#pragma pack(push, 1)
typedef struct {
    uint8_t  magic;           // 0xF1
    uint8_t  flight_state;    // Daucus state at sample time
    uint16_t seq;             // sample sequence counter
    uint32_t t_us;            // micros() timestamp
    int32_t  ch_uv[4];        // tared differential microvolts (CH0..CH2 from U1, CH3 from U2)
} daucus_exp_rec_t;
#pragma pack(pop)
DAUCUS_STATIC_ASSERT(sizeof(daucus_exp_rec_t) == 24, "daucus_exp_rec_t must be 24 bytes");

#endif // DAUCUS_PROTOCOL_H
