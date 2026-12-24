// =====================================================================
//  Daucus Flight Computer — Main Avionics Firmware
//
//  Target: Seeed Studio XIAO RP2350 (arduino-pico core)
//          Arduino IDE: Tools -> Flash Size -> "2MB (Sketch: 1MB, FS: 1MB)"
//  Hardware: hardware/Daucus-12-24.enet
//
//  Required libraries:
//    - Voltino_TriSense_Library (>= 1.7.1)
//    - TriSenseINSLIB (set DAUCUS_USE_INSLIB 0 to fall back to TriFusion)
//    - LoRa (sandeepmistry)
//    - Adafruit NeoPixel
//    - Built-in arduino-pico: Wire, SPI, Servo, LittleFS
//
//  Core split:
//    Core 0 : TriSensePro (IMU SPI0 + Baro/Mag I2C0), TriSenseINS + 3-axis
//             Kalman estimator (200 Hz), flight state machine, apogee
//             detection, parachute servo, optional Experiment board I2C
//             control (0x42), LittleFS flight logging, RGB/buzzer, USB CLI.
//    Core 1 : LK76 GPS on hardware UART0 (Serial1, GPIO0/1) + LoRa Ra-02
//             telemetry downlink on SPI1 (GPIO10/11/12/20/21/6).
// =====================================================================

#include <Arduino.h>
#include <SPI.h>
#include <Wire.h>
#include <Servo.h>
#include <LittleFS.h>
#include <LoRa.h>
#include <Adafruit_NeoPixel.h>
#include <TriSense.h>

#include <math.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#ifndef DAUCUS_USE_INSLIB
#  define DAUCUS_USE_INSLIB 1
#endif
#if DAUCUS_USE_INSLIB
#  include <TriSenseINS.h>
bool core1_separate_stack = true;  // INSLIB needs ~6.8 kB stack on Core 0
#endif

#include "daucus_protocol.h"
#include "daucus_kf.h"
#include "daucus_params.h"
#include "daucus_tvc.h"
#include "daucus_imu_compat.h"
#include "daucus_nmea.h"
#include "daucus_usb_tx.h"

// Forward declarations for Arduino IDE auto-prototyping safety
struct AttitudeSnap;
struct LoraSnapshot;

// =====================================================================
//  1. HARDWARE PINOUT (from hardware/Daucus-12-24.enet)
// =====================================================================
// Voltino TriSensePro (U28): IMU on SPI0, BMP580 + AK09918C on I2C0
static const uint8_t DAUCUS_PIN_IMU_SCK    = 2;    // D8
static const uint8_t DAUCUS_PIN_IMU_MOSI   = 3;    // D10
static const uint8_t DAUCUS_PIN_IMU_MISO   = 4;    // D9
static const uint8_t DAUCUS_PIN_IMU_CS     = 5;    // D3
static const uint8_t DAUCUS_PIN_I2C_SDA    = 16;   // D14 (I2C0 / Wire)
static const uint8_t DAUCUS_PIN_I2C_SCL    = 17;   // D13 (I2C0 / Wire)

// LK76 GPS on hardware UART0 (Serial1).
//   Header GPS : 1=GND 2=GPIO1(RX) 3=GPIO0(TX) 4=nc 5=3V3
//   uSup uGPS  : 1=GND 2=3V3 3=GPIO0(TX) 4=GPIO1(RX)
static const uint8_t DAUCUS_PIN_GPS_TX     = 0;    // D6 (RP2350 TX -> GPS RX)
static const uint8_t DAUCUS_PIN_GPS_RX     = 1;    // D7 (RP2350 RX <- GPS TX)

// LoRa Ra-02 SX1278 (LORA1) on SPI1
static const uint8_t DAUCUS_PIN_LORA_SCK   = 10;   // D17
static const uint8_t DAUCUS_PIN_LORA_MOSI  = 11;   // D15
static const uint8_t DAUCUS_PIN_LORA_MISO  = 12;   // D16
static const uint8_t DAUCUS_PIN_LORA_CS    = 20;   // D12 (NSS)
static const uint8_t DAUCUS_PIN_LORA_RST   = 21;   // D11 (RESET)
static const uint8_t DAUCUS_PIN_LORA_DIO0  = 6;    // D4  (DIO0)

// Actuators, UI & Breakwire
static const uint8_t DAUCUS_PIN_SERVO1     = 9;    // D18 (SR1_5V1 ch1 — chute OR TVC X)
static const uint8_t DAUCUS_PIN_SERVO2     = 7;    // D5  (SR1_5V1 ch2 — aux   OR TVC Y)
static const uint8_t DAUCUS_PIN_RGB        = 28;   // D2  (SK6812 via 200R R3 / SR1_5V1 ch3)
static const uint8_t DAUCUS_PIN_BUZZER     = 27;   // D1  (FUET-1230 4kHz piezo / SR1_5V1 ch4)
static const uint8_t DAUCUS_PIN_TRH        = 26;   // D0  (TRH1/TRH2 breakwire, 10k pull-down)

// Rates & limits
static const uint32_t TRISENSE_SPI_HZ      = 10000000UL;
static const uint32_t NAV_RATE_HZ          = 200UL;
static const uint32_t BARO_RATE_HZ         = 50UL;
static const uint32_t LOG_RATE_HZ          = 50UL;
static const uint32_t GPS_BAUD_DEFAULT     = 9600UL;
static const uint32_t GPS_BAUD_FAST        = 115200UL;
static const float    GYRO_CAL_MAX_DPS     = 10.0f;

// =====================================================================
//  2. DATA STRUCTURES & SHARED STATE
// =====================================================================
struct AttitudeSnap {
    float R[3][3];         // body -> pad-ENU
    float q[4];            // (w, x, y, z) body -> pad-ENU
    float a_pad[3];        // gravity-free world accel (m/s^2, ENU)
    float w_body_dps[3];   // body-frame gyro rates [deg/s] (TriSense axes)
    float w_abs_dps;       // |gyro| sum deg/s
    float roll, pitch, yaw;// deg
    float hz;
    bool  a_valid;
    bool  fresh;
};

struct LoraSnapshot {
    daucus_tlm_t pkt;
    uint32_t     period_ms;
    uint32_t     freq_hz;
    uint8_t      tx_dbm;
};

// Parameters
static daucus_params_t s_params;
#define PRM(ID) (s_params.v[DAUCUS_P_##ID])

// Sensors & INS
static TriSense          s_sensor;
static AdvancedTriFusion s_fusion(&s_sensor.imu, &s_sensor.mag);
#if DAUCUS_USE_INSLIB
static TriSenseINS       s_ins(s_sensor);
#endif
static AttitudeSnap      s_att;

// Actuators & UI
static Servo             s_servo1;
static Servo             s_servo2;
static Servo             s_servo_chute;     // used on GPIO28/27 when TVC owns GPIO9/7
static uint8_t           s_chute_attached_pin = 0;
static DaucusUsbTx       s_usb;             // all USB output goes through this ring
static Adafruit_NeoPixel s_rgb(1, DAUCUS_PIN_RGB, NEO_GRB + NEO_KHZ800);

// TVC controller state
static daucus_tvc_t      s_tvc;
static uint32_t          s_tvc_circle_t0  = 0;
static bool              s_tvc_circle_on  = false;

// Kalman estimator (ENU: East, North, Up)
static daucus_kf_t       s_kx, s_ky, s_kz;
static bool              s_have_pad_ref   = false;
static float             s_pad_pressure   = 101325.0f;
static float             s_baro_h_scale   = 288.15f / 0.0065f;
static float             s_last_pressure  = 101325.0f;
static float             s_last_temp_c    = 20.0f;
static float             s_pad_press_lpf  = 0.0f;  // ~1 s average, becomes the pad reference on ARM
static bool              s_have_origin    = false;
static int32_t           s_origin_lat     = 0;
static int32_t           s_origin_lon     = 0;
static float             s_m_per_rad_lat  = 6367000.0f;
static float             s_m_per_rad_lon  = 6367000.0f;
static uint32_t          s_last_gps_ms    = 0;
static uint8_t           s_gps_rejects    = 0;
static uint8_t           s_baro_rejects   = 0;
static GpsFix            s_gps;

// Flight state machine
static daucus_state_t    s_state          = DAUCUS_ST_BOOT;
static uint16_t          s_flags          = 0;
static uint32_t          s_launch_ms      = 0;
static uint32_t          s_apogee_ms      = 0;
static uint32_t          s_landed_ms      = 0;
static uint32_t          s_quiet_since_ms = 0;
static uint32_t          s_hi_g_since_ms  = 0;
static uint32_t          s_att_fresh_ms   = 0;     // last INS epoch (IMU health)
static bool              s_trh_was_in     = false;
static bool              s_chute_deployed = false;
static uint32_t          s_servo_dep_ms   = 0;
static uint16_t          s_servo1_us      = 1000;
static uint16_t          s_servo2_us      = 1000;
static uint16_t          s_chute_us       = 1000;
static daucus_apogee_t   s_apogee;
static bool              s_raw_stream     = false;
static bool              s_rgb_override   = false;
static uint32_t          s_rgb_ov_until   = 0;

// Experiment board (optional I2C slave at 0x42)
static bool                 s_exp_present  = false;
static uint8_t              s_exp_fails    = 0;
static uint8_t              s_exp_cmd_seq  = 0;
static daucus_exp_status_t  s_exp_st;

// Flash logging (LittleFS on XIAO RP2350 internal 2 MB flash)
static bool              s_fs_ok          = false;
static bool              s_logging        = false;
static File              s_log_file;
static uint16_t          s_log_flight_id  = 0;
static uint32_t          s_log_rec_count  = 0;
static uint32_t          s_log_dropped    = 0;
static const uint16_t    LOG_CHUNK_RECS   = 32;    // 32 * 76 B = 2432 B per LittleFS write
static const uint16_t    LOG_RING_RECS    = 1024;  // 78 kB of RAM = 20 s at 50 Hz
static const uint16_t    LOG_PRE_RECS     = 200;   // 4 s kept from before liftoff
static const uint32_t    LOG_FS_RESERVE   = 16384; // params.bin must always fit
static daucus_log_rec_t  s_log_ring[LOG_RING_RECS];
static uint16_t          s_log_tail       = 0;
static uint16_t          s_log_n          = 0;
static bool              s_log_hold       = false; // ARMED: keep in RAM only
static uint32_t          s_fs_total       = 0;     // cached: LittleFS.info() walks the whole FS
static uint32_t          s_fs_used        = 0;
static bool              s_dump_active    = false;
static File              s_dump_file;

// Cross-core seqlocks
static volatile bool     s_core0_ready    = false;
static volatile uint32_t s_gps_seq        = 0;
static GpsFix            s_gps_shared;

static volatile uint32_t s_tlm_seq        = 0;
static LoraSnapshot      s_tlm_shared;
static volatile bool     s_lora_ok        = false;
static volatile uint32_t s_lora_tx_count  = 0;

// Buzzer queue (simple non-blocking tone sequence)
static uint32_t          s_buzz_off_ms    = 0;
static uint32_t          s_last_beacon_ms = 0;

// =====================================================================
//  3. CROSS-CORE HANDOVER & HELPERS
// =====================================================================
static inline bool state_in_flight(void)
{
    return s_state == DAUCUS_ST_ASCENT || s_state == DAUCUS_ST_APOGEE || s_state == DAUCUS_ST_DESCENT;
}

static inline void gps_publish(const GpsFix *g)
{
    s_gps_seq++;
    __atomic_thread_fence(__ATOMIC_RELEASE);
    s_gps_shared = *g;
    __atomic_thread_fence(__ATOMIC_RELEASE);
    s_gps_seq++;
}

static inline bool gps_acquire(GpsFix *g)
{
    uint32_t a = s_gps_seq;
    if (a & 1u) return false;
    __atomic_thread_fence(__ATOMIC_ACQUIRE);
    *g = s_gps_shared;
    __atomic_thread_fence(__ATOMIC_ACQUIRE);
    return s_gps_seq == a;
}

static inline void tlm_publish(const LoraSnapshot *s)
{
    s_tlm_seq++;
    __atomic_thread_fence(__ATOMIC_RELEASE);
    s_tlm_shared = *s;
    __atomic_thread_fence(__ATOMIC_RELEASE);
    s_tlm_seq++;
}

static inline bool tlm_acquire(LoraSnapshot *s)
{
    uint32_t a = s_tlm_seq;
    if (a & 1u) return false;
    __atomic_thread_fence(__ATOMIC_ACQUIRE);
    *s = s_tlm_shared;
    __atomic_thread_fence(__ATOMIC_ACQUIRE);
    return s_tlm_seq == a;
}

static int16_t clamp_i16(float v)
{
    if (!isfinite(v)) return 0;
    if (v >  32767.0f) return  32767;
    if (v < -32768.0f) return -32768;
    return (int16_t)lrintf(v);
}

static int32_t clamp_i32(float v)
{
    if (!isfinite(v)) return 0;
    if (v >  2e9f) return  2000000000L;
    if (v < -2e9f) return -2000000000L;
    return (int32_t)lrintf(v);
}

static inline bool tvc_enabled(void) { return PRM(TVC_ENABLE) > 0.5f; }

static uint8_t chute_servo_pin(void)
{
    const int p = (int)lrintf(PRM(SRV_PIN));
    if (p <= 0) return 0; // no parachute servo (e.g. motor ejection)
    if (tvc_enabled()) {
        // TVC owns GPIO9 (Ch1) and GPIO7 (Ch2); parachute uses Ch3 (GPIO28) or Ch4 (GPIO27)
        if (p == DAUCUS_PIN_BUZZER) return DAUCUS_PIN_BUZZER;
        return DAUCUS_PIN_RGB; // default Ch3 (GPIO28) in TVC mode
    }
    if (p == DAUCUS_PIN_SERVO2) return DAUCUS_PIN_SERVO2;
    if (p == DAUCUS_PIN_RGB)    return DAUCUS_PIN_RGB;
    if (p == DAUCUS_PIN_BUZZER) return DAUCUS_PIN_BUZZER;
    return DAUCUS_PIN_SERVO1;
}

static inline bool rgb_pin_free(void)  { return chute_servo_pin() != DAUCUS_PIN_RGB; }
static inline bool buzz_pin_free(void) { return chute_servo_pin() != DAUCUS_PIN_BUZZER; }

static void buzz_start(uint16_t freq_hz, uint16_t dur_ms)
{
    if (!buzz_pin_free()) return;
    tone(DAUCUS_PIN_BUZZER, freq_hz);
    s_buzz_off_ms = millis() + dur_ms;
    if (s_buzz_off_ms == 0) s_buzz_off_ms = 1;
}

static void buzz_service(uint32_t now_ms)
{
    if (!buzz_pin_free()) return;
    if (s_buzz_off_ms != 0 && (int32_t)(now_ms - s_buzz_off_ms) >= 0) {
        noTone(DAUCUS_PIN_BUZZER);
        s_buzz_off_ms = 0;
    }
    // Recovery audio beacon after landing
    if (s_state == DAUCUS_ST_LANDED && (uint32_t)(now_ms - s_last_beacon_ms) >= 2000u) {
        s_last_beacon_ms = now_ms;
        buzz_start(4000, 180);
    }
}

static void rgb_set(uint8_t r, uint8_t g, uint8_t b)
{
    if (!rgb_pin_free()) return;
    s_rgb.setPixelColor(0, s_rgb.Color(r, g, b));
    s_rgb.show();
}

static void rgb_service(uint32_t now_ms)
{
    static uint32_t last_ms = 0;
    if (!rgb_pin_free()) return;
    if ((uint32_t)(now_ms - last_ms) < 80u) return;
    last_ms = now_ms;

    if (s_rgb_override) {
        if ((int32_t)(now_ms - s_rgb_ov_until) < 0) return;
        s_rgb_override = false;
    }

    const uint32_t phase = now_ms % 1000u;
    switch (s_state) {
    case DAUCUS_ST_BOOT:
        rgb_set(40, 0, 60);
        break;
    case DAUCUS_ST_IDLE:
        if (s_flags & DAUCUS_FL_GPS_FIX)
            rgb_set(0, phase < 250u ? 40 : 4, phase < 250u ? 30 : 8);
        else
            rgb_set(0, 0, phase < 250u ? 45 : 4);
        break;
    case DAUCUS_ST_ARMED:
        if (s_flags & DAUCUS_FL_GPS_FIX)
            rgb_set(0, 65, 0);
        else
            rgb_set(phase < 500u ? 55 : 0, 55, 0);
        break;
    case DAUCUS_ST_ASCENT:
        rgb_set(80, 35, 0);
        break;
    case DAUCUS_ST_APOGEE:
        rgb_set(90, 90, 90);
        break;
    case DAUCUS_ST_DESCENT:
        rgb_set(0, 50, 75);
        break;
    case DAUCUS_ST_LANDED:
        if (phase < 120u || (phase >= 220u && phase < 340u))
            rgb_set(70, 90, 70);
        else
            rgb_set(0, 12, 0);
        break;
    case DAUCUS_ST_TEST:
        rgb_set(phase < 500u ? 55 : 15, 0, phase < 500u ? 55 : 15);
        break;
    default: // ERROR
        rgb_set((now_ms / 150u) & 1u ? 90 : 0, 0, 0);
        break;
    }
}

// =====================================================================
//  4. PARACHUTE & TVC SERVO CONTROL
// =====================================================================
static void servo_write_ch(uint8_t ch, uint16_t us)
{
    if (us < 500u) us = 500u;
    if (us > 2500u) us = 2500u;
    if (ch == 1) {
        if (!s_servo1.attached()) s_servo1.attach(DAUCUS_PIN_SERVO1, 500, 2500);
        s_servo1.writeMicroseconds(us);
        s_servo1_us = us;
    } else if (ch == 2) {
        if (!s_servo2.attached()) s_servo2.attach(DAUCUS_PIN_SERVO2, 500, 2500);
        s_servo2.writeMicroseconds(us);
        s_servo2_us = us;
    } else if (ch == 3 || ch == 4) {
        const uint8_t pin = (ch == 3) ? DAUCUS_PIN_RGB : DAUCUS_PIN_BUZZER;
        if (s_servo_chute.attached() && s_chute_attached_pin != pin) s_servo_chute.detach();
        if (!s_servo_chute.attached()) {
            s_servo_chute.attach(pin, 500, 2500);
            s_chute_attached_pin = pin;
        }
        s_servo_chute.writeMicroseconds(us);
        s_chute_us = us;
    }
}

static void servo_write_primary(uint16_t us)
{
    const uint8_t pin = chute_servo_pin();
    if (pin == 0) return;
    if (pin == DAUCUS_PIN_SERVO1)      { servo_write_ch(1, us); s_chute_us = us; }
    else if (pin == DAUCUS_PIN_SERVO2) { servo_write_ch(2, us); s_chute_us = us; }
    else if (pin == DAUCUS_PIN_RGB)    { servo_write_ch(3, us); }
    else if (pin == DAUCUS_PIN_BUZZER) { servo_write_ch(4, us); }
}

static void tvc_apply_deg(float x_deg, float y_deg)
{
    const float lim = PRM(TVC_MAX_DEG);
    x_deg = daucus_tvc_clamp(x_deg, -lim, lim);
    y_deg = daucus_tvc_clamp(y_deg, -lim, lim);
    s_tvc.cmd_x_deg = x_deg;
    s_tvc.cmd_y_deg = y_deg;
    servo_write_ch(1, daucus_tvc_deg_to_us(x_deg, PRM(TVC_X_TRIM_US), PRM(TVC_US_PER_DEG), PRM(TVC_X_SIGN)));
    servo_write_ch(2, daucus_tvc_deg_to_us(y_deg, PRM(TVC_Y_TRIM_US), PRM(TVC_US_PER_DEG), PRM(TVC_Y_SIGN)));
}

static void tvc_center(void)
{
    if (!tvc_enabled()) return;
    tvc_apply_deg(0.0f, 0.0f);
}

// Channel 2 (GPIO7) as backup parachute servo: only in classic mode and only
// when it is not the primary channel already (in TVC mode it is TVC Y).
static void servo_write_aux(uint16_t us)
{
    if (tvc_enabled() || chute_servo_pin() == DAUCUS_PIN_SERVO2) return;
    servo_write_ch(2, us);
}

static void servo_lock_parachute(void)
{
    s_chute_deployed = false;
    s_flags &= (uint16_t)~DAUCUS_FL_CHUTE_DEP;
    servo_write_primary((uint16_t)lrintf(PRM(SRV_LOCK_US)));
    servo_write_aux((uint16_t)lrintf(PRM(SRV_AUX_LOCK_US)));
}

static void servo_deploy_parachute(uint32_t now_ms)
{
    s_chute_deployed = true;
    s_servo_dep_ms   = now_ms;
    s_flags |= DAUCUS_FL_CHUTE_DEP;
    servo_write_primary((uint16_t)lrintf(PRM(SRV_DEPLOY_US)));
    servo_write_aux((uint16_t)lrintf(PRM(SRV_AUX_DEP_US)));
    buzz_start(4000, 350);
}

// (Re)assign GPIO9/7/28/27 after boot or after srv.pin / tvc.enable changed.
static void actuators_begin(void)
{
    if (s_servo1.attached())      s_servo1.detach();
    if (s_servo2.attached())      s_servo2.detach();
    if (s_servo_chute.attached()) s_servo_chute.detach();
    noTone(DAUCUS_PIN_BUZZER);
    s_buzz_off_ms   = 0;
    s_tvc_circle_on = false;

    if (buzz_pin_free()) {
        pinMode(DAUCUS_PIN_BUZZER, OUTPUT);
        digitalWrite(DAUCUS_PIN_BUZZER, LOW);
    }
    if (rgb_pin_free()) {
        s_rgb.begin();
        s_rgb.setBrightness(60);
    }
    tvc_center();
    servo_lock_parachute();
}

static void servo_service(uint32_t now_ms)
{
    const float hold_s = PRM(SRV_HOLD_S);
    if (s_chute_deployed && hold_s > 0.1f && s_state == DAUCUS_ST_LANDED) {
        if ((uint32_t)(now_ms - s_servo_dep_ms) > (uint32_t)(hold_s * 1000.0f)) {
            if (s_servo1.attached()) s_servo1.detach();
            if (s_servo2.attached()) s_servo2.detach();
            if (s_servo_chute.attached()) s_servo_chute.detach();
        }
    }
    if (s_tvc_circle_on) {
        if (s_state != DAUCUS_ST_TEST) {
            s_tvc_circle_on = false;
            tvc_center();
        } else {
            const uint32_t el = (uint32_t)(now_ms - s_tvc_circle_t0);
            if (el >= 2500u) {
                s_tvc_circle_on = false;
                tvc_center();
            } else {
                const float ang = (float)el * (2.0f * 3.14159265f / 1250.0f);
                const float amp = PRM(TVC_MAX_DEG) * 0.85f;
                tvc_apply_deg(amp * cosf(ang), amp * sinf(ang));
            }
        }
    }
}

// =====================================================================
//  5. PERSISTENT PARAMETERS & LITTLEFS FLIGHT LOGGING (XIAO RP2350 Flash)
// =====================================================================
static const char *PARAMS_PATH = "/params.bin";

static bool params_load(void)
{
    daucus_params_defaults(&s_params);
    if (!s_fs_ok) return false;
    File f = LittleFS.open(PARAMS_PATH, "r");
    if (!f) return false;
    daucus_params_t tmp;
    const size_t got = f.read((uint8_t *)&tmp, sizeof(tmp));
    f.close();
    if (got == sizeof(tmp) && daucus_params_valid(&tmp)) {
        s_params = tmp;
        return true;
    }
    return false;
}

static bool params_save(void)
{
    if (!s_fs_ok) return false;
    daucus_params_seal(&s_params);
    File f = LittleFS.open(PARAMS_PATH, "w");
    if (!f) return false;
    const size_t wr = f.write((const uint8_t *)&s_params, sizeof(s_params));
    f.close();
    return wr == sizeof(s_params);
}

static uint16_t log_next_flight_id(void)
{
    uint16_t best = 0;
    Dir dir = LittleFS.openDir("/");
    while (dir.next()) {
        const String name = dir.fileName();
        if (name.startsWith("flt_") && name.endsWith(".bin")) {
            int id = atoi(name.c_str() + 4);
            if (id > best) best = (uint16_t)id;
        }
    }
    return (uint16_t)(best + 1u);
}

static void fs_refresh(void)
{
    FSInfo info;
    if (s_fs_ok && LittleFS.info(info)) {
        s_fs_total = (uint32_t)info.totalBytes;
        s_fs_used  = (uint32_t)info.usedBytes;
    }
}

static inline uint32_t fs_free_bytes(void)
{
    return (s_fs_total > s_fs_used) ? (s_fs_total - s_fs_used) : 0u;
}

static void log_path(char *out, size_t n)
{
    snprintf(out, n, "/flt_%03u.bin", (unsigned)s_log_flight_id);
}

/** Write one contiguous chunk of the RAM ring to flash. */
static void log_write_chunk(void)
{
    uint16_t k = s_log_n;
    if (k > LOG_CHUNK_RECS)             k = LOG_CHUNK_RECS;
    if (k > LOG_RING_RECS - s_log_tail) k = (uint16_t)(LOG_RING_RECS - s_log_tail);
    if (k == 0) return;
    const uint32_t bytes = (uint32_t)k * sizeof(daucus_log_rec_t);
    if (fs_free_bytes() >= LOG_FS_RESERVE + bytes &&
        s_log_file.write((const uint8_t *)&s_log_ring[s_log_tail], bytes) == bytes) {
        s_log_file.flush();
        s_fs_used       += bytes;
        s_log_rec_count += k;
    } else {
        s_log_dropped += k;
    }
    s_log_tail = (uint16_t)((s_log_tail + k) % LOG_RING_RECS);
    s_log_n    = (uint16_t)(s_log_n - k);
}

/**
 * Called every loop. A flash write stalls both cores for tens of ms, so it is
 * paced, and postponed while TVC steers unless the RAM ring is getting full.
 */
static void log_service(uint32_t now_ms, bool defer)
{
    static uint32_t last_ms = 0;
    if (!s_logging || s_log_hold || s_log_n < LOG_CHUNK_RECS) return;
    if (defer && s_log_n < (LOG_RING_RECS / 4u) * 3u) return;
    if ((uint32_t)(now_ms - last_ms) < 150u) return;
    last_ms = now_ms;
    log_write_chunk();
}

static bool log_start(void)
{
    if (s_logging) return true;
    if (!s_fs_ok) return false;
    fs_refresh();
    if (fs_free_bytes() < LOG_FS_RESERVE + 8192u) return false;
    s_log_flight_id = log_next_flight_id();
    char path[24];
    log_path(path, sizeof(path));
    s_log_file = LittleFS.open(path, "w");
    if (!s_log_file) return false;
    s_log_rec_count = 0;
    s_log_dropped   = 0;
    s_log_tail      = 0;
    s_log_n         = 0;
    s_log_hold      = false;
    s_logging       = true;
    s_flags |= DAUCUS_FL_LOGGING;
    return true;
}

static void log_stop(void)
{
    if (!s_logging) return;
    const bool never_flew = s_log_hold;
    while (!never_flew && s_log_n > 0) log_write_chunk();
    s_log_file.close();
    if (never_flew) {                    // disarmed on the pad: drop the empty file
        char path[24];
        log_path(path, sizeof(path));
        LittleFS.remove(path);
    }
    s_log_n    = 0;
    s_log_hold = false;
    s_logging  = false;
    s_flags &= (uint16_t)~DAUCUS_FL_LOGGING;
    fs_refresh();
}

static void log_append(const daucus_log_rec_t *r)
{
    if (!s_logging) return;
    const uint16_t limit = s_log_hold ? LOG_PRE_RECS : LOG_RING_RECS;
    while (s_log_n >= limit) {           // forget the oldest record
        s_log_tail = (uint16_t)((s_log_tail + 1u) % LOG_RING_RECS);
        s_log_n--;
        if (!s_log_hold) s_log_dropped++;
    }
    s_log_ring[(s_log_tail + s_log_n) % LOG_RING_RECS] = *r;
    s_log_n++;
}

// =====================================================================
//  6. ATTITUDE & ESTIMATOR (TriSenseINS + 3-axis Kalman Filter)
// =====================================================================
static void quat_from_matrix(const float R[3][3], float q[4])
{
    const float tr = R[0][0] + R[1][1] + R[2][2];
    if (tr > 0.0f) {
        float s = sqrtf(tr + 1.0f) * 2.0f;
        q[0] = 0.25f * s;
        q[1] = (R[2][1] - R[1][2]) / s;
        q[2] = (R[0][2] - R[2][0]) / s;
        q[3] = (R[1][0] - R[0][1]) / s;
    } else if (R[0][0] > R[1][1] && R[0][0] > R[2][2]) {
        float s = sqrtf(1.0f + R[0][0] - R[1][1] - R[2][2]) * 2.0f;
        q[0] = (R[2][1] - R[1][2]) / s;
        q[1] = 0.25f * s;
        q[2] = (R[0][1] + R[1][0]) / s;
        q[3] = (R[0][2] + R[2][0]) / s;
    } else if (R[1][1] > R[2][2]) {
        float s = sqrtf(1.0f + R[1][1] - R[0][0] - R[2][2]) * 2.0f;
        q[0] = (R[0][2] - R[2][0]) / s;
        q[1] = (R[0][1] + R[1][0]) / s;
        q[2] = 0.25f * s;
        q[3] = (R[1][2] + R[2][1]) / s;
    } else {
        float s = sqrtf(1.0f + R[2][2] - R[0][0] - R[1][1]) * 2.0f;
        q[0] = (R[1][0] - R[0][1]) / s;
        q[1] = (R[0][2] + R[2][0]) / s;
        q[2] = (R[1][2] + R[2][1]) / s;
        q[3] = 0.25f * s;
    }
    const float n = sqrtf(q[0]*q[0] + q[1]*q[1] + q[2]*q[2] + q[3]*q[3]);
    if (n > 1e-6f) { q[0] /= n; q[1] /= n; q[2] /= n; q[3] /= n; }
    else           { q[0] = 1.0f; q[1] = q[2] = q[3] = 0.0f; }
}

static void ins_to_pad_enu(const float Rn[3][3], float R[3][3])
{
    for (uint8_t j = 0; j < 3; j++) {
        const float m = (j == 0) ? 1.0f : -1.0f;
        R[0][j] =  Rn[1][j] * m;
        R[1][j] =  Rn[0][j] * m;
        R[2][j] = -Rn[2][j] * m;
    }
}

static void imu_cal_apply(void)
{
    s_sensor.imu.setAccelOffset(PRM(IMU_ACC_OFF_X), PRM(IMU_ACC_OFF_Y), PRM(IMU_ACC_OFF_Z));
    s_sensor.imu.setAccelScale(PRM(IMU_ACC_SCL_X), PRM(IMU_ACC_SCL_Y), PRM(IMU_ACC_SCL_Z));
    float hi[3] = { PRM(IMU_MAG_HI_X), PRM(IMU_MAG_HI_Y), PRM(IMU_MAG_HI_Z) };
    float si[3][3] = {
        { PRM(IMU_MAG_SI_00), PRM(IMU_MAG_SI_01), PRM(IMU_MAG_SI_02) },
        { PRM(IMU_MAG_SI_10), PRM(IMU_MAG_SI_11), PRM(IMU_MAG_SI_12) },
        { PRM(IMU_MAG_SI_20), PRM(IMU_MAG_SI_21), PRM(IMU_MAG_SI_22) }
    };
#if DAUCUS_USE_INSLIB
    s_ins.setMagCalibration(hi, si);
    s_ins.setDeclination(PRM(MAG_DECL_DEG));
#else
    s_fusion.setMagCalibration(hi, si);
#endif
}

static bool gyro_offset_sane(void)
{
    float o[3];
    s_sensor.imu.getGyroOffset(o[0], o[1], o[2]);
    for (uint8_t i = 0; i < 3; i++) {
        if (!isfinite(o[i]) || fabsf(o[i]) > GYRO_CAL_MAX_DPS) return false;
    }
    return true;
}

static bool sensors_begin(void)
{
    Wire.setSDA(DAUCUS_PIN_I2C_SDA);
    Wire.setSCL(DAUCUS_PIN_I2C_SCL);

    SPI.setSCK(DAUCUS_PIN_IMU_SCK);
    SPI.setRX(DAUCUS_PIN_IMU_MISO);
    SPI.setTX(DAUCUS_PIN_IMU_MOSI);

    const bool ok = s_sensor.beginAll(MODE_HYBRID, DAUCUS_PIN_IMU_CS, TRISENSE_SPI_HZ, Wire);
    Wire.setClock(400000);
    Wire.setTimeout(10, true);

    if (ok) s_flags |= (DAUCUS_FL_IMU_OK | DAUCUS_FL_BARO_OK | DAUCUS_FL_MAG_OK);

    s_sensor.imu.setAccelFS(AFS_16G);
    s_sensor.imu.setGyroFS(GFS_2000DPS);
    s_sensor.imu.setFIFOMode(FIFO_16BIT);

    memset(&s_att, 0, sizeof(s_att));
    s_att.R[0][0] = s_att.R[1][1] = s_att.R[2][2] = 1.0f;
    s_att.q[0] = 1.0f;

    imu_cal_apply();

#if DAUCUS_USE_INSLIB
    TriSenseINSConfig cfg;
    cfg.navRateHz     = (uint16_t)NAV_RATE_HZ;
    cfg.baroRateHz    = (uint16_t)BARO_RATE_HZ;
    cfg.magRateHz     = 50;
    cfg.gnssLatencyMs = (uint16_t)lrintf(PRM(GPS_LATENCY_MS));
    cfg.autoZupt      = true;
    // Keep IMU at 1 kHz so 128-packet FIFO gives 128 ms margin during LittleFS flash writes
    s_ins.setMounting(TriSenseINSMount::ComponentsUp);
    s_ins.begin(cfg);
    if (!gyro_offset_sane()) {
        s_sensor.imu.setGyroOffset(PRM(IMU_GYR_OFF_X), PRM(IMU_GYR_OFF_Y), PRM(IMU_GYR_OFF_Z));
        s_ins.reset();
    } else if (PRM(IMU_GYR_OFF_X) != 0.0f || PRM(IMU_GYR_OFF_Y) != 0.0f || PRM(IMU_GYR_OFF_Z) != 0.0f) {
        float bt[3];
        s_sensor.imu.getGyroOffset(bt[0], bt[1], bt[2]);
        if (fabsf(bt[0] - PRM(IMU_GYR_OFF_X)) > 1.5f ||
            fabsf(bt[1] - PRM(IMU_GYR_OFF_Y)) > 1.5f ||
            fabsf(bt[2] - PRM(IMU_GYR_OFF_Z)) > 1.5f) {
            // Board moved during boot: fall back to saved gyro calibration
            s_sensor.imu.setGyroOffset(PRM(IMU_GYR_OFF_X), PRM(IMU_GYR_OFF_Y), PRM(IMU_GYR_OFF_Z));
            s_ins.reset();
        }
    }
#else
    s_sensor.autoCalibrateGyro(800);
    if (!gyro_offset_sane())
        s_sensor.imu.setGyroOffset(PRM(IMU_GYR_OFF_X), PRM(IMU_GYR_OFF_Y), PRM(IMU_GYR_OFF_Z));
    s_fusion.initOrientation(200);
#endif
    return ok;
}

static void estimator_set_origin(int32_t lat_1e7, int32_t lon_1e7)
{
    s_origin_lat = lat_1e7;
    s_origin_lon = lon_1e7;
    const float lat = (float)lat_1e7 * 1e-7f * (float)DEG_TO_RAD;
    const float s   = sinf(lat);
    const float e2  = 6.69437999014e-3f;
    const float w   = 1.0f - e2 * s * s;
    const float a   = 6378137.0f;
    const float rw  = sqrtf(w);
    s_m_per_rad_lon = (a / rw) * cosf(lat);
    s_m_per_rad_lat = (a * (1.0f - e2)) / (w * rw);
    s_have_origin   = true;
}

static void estimator_reset(void)
{
    daucus_kf_reset(&s_kx, 0.0f, 0.0f, 50.0f, 2.0f, 0.5f);
    daucus_kf_reset(&s_ky, 0.0f, 0.0f, 50.0f, 2.0f, 0.5f);
    daucus_kf_reset(&s_kz, 0.0f, 0.0f, 0.5f,  0.5f, 0.5f);
    s_gps_rejects  = 0;
    s_baro_rejects = 0;
}

static void estimator_set_pad_ref(float pressure_pa, float temp_c)
{
    if (pressure_pa < 30000.0f || pressure_pa > 120000.0f) return;
    s_pad_pressure = pressure_pa;
    const float t_k = (temp_c > -40.0f && temp_c < 70.0f) ? (temp_c + 273.15f) : 288.15f;
    s_baro_h_scale  = t_k / 0.0065f;
    s_have_pad_ref  = true;
    s_flags |= DAUCUS_FL_PAD_REF;

    if (PRM(PAD_LAT_DEG) != 0.0f || PRM(PAD_LON_DEG) != 0.0f) {
        estimator_set_origin((int32_t)lrintf(PRM(PAD_LAT_DEG) * 1e7f),
                             (int32_t)lrintf(PRM(PAD_LON_DEG) * 1e7f));
    } else if (s_gps.valid && s_gps.fix >= 2) {
        estimator_set_origin(s_gps.lat_1e7, s_gps.lon_1e7);
    }
    estimator_reset();
}

static float baro_height_m(float pressure_pa)
{
    if (!s_have_pad_ref || pressure_pa <= 1000.0f) return 0.0f;
    return s_baro_h_scale * (1.0f - powf(pressure_pa / s_pad_pressure, 0.1902632f));
}

static float accel_mag_g(void)
{
    if (!s_att.a_valid) return 1.0f;
    const float fx = s_att.a_pad[0], fy = s_att.a_pad[1], fz = s_att.a_pad[2] + 9.80665f;
    return sqrtf(fx*fx + fy*fy + fz*fz) * (1.0f / 9.80665f);
}

static void attitude_step(bool in_flight)
{
    static bool was_in_flight = false;
#if DAUCUS_USE_INSLIB
    if (in_flight != was_in_flight) s_ins.setAutoZupt(!in_flight);
    was_in_flight = in_flight;
    s_att.fresh = s_ins.update();
    if (!s_att.fresh) return;

    float Rn[3][3];
    if (s_ins.getRotationMatrix(Rn)) {
        ins_to_pad_enu(Rn, s_att.R);
        quat_from_matrix(s_att.R, s_att.q);
    }
    float wr = 0.0f, wp = 0.0f, wy = 0.0f;
    if (s_ins.getAngularRate(wr, wp, wy)) {
        s_att.w_body_dps[0] =  wr;
        s_att.w_body_dps[1] = -wp;
        s_att.w_body_dps[2] = -wy;
        s_att.w_abs_dps = fabsf(wr) + fabsf(wp) + fabsf(wy);
    }

    float an = 0.0f, ae = 0.0f, ad = 0.0f;
    if (s_ins.getAccelerationNED(an, ae, ad)) {
        s_att.a_pad[0] = ae;
        s_att.a_pad[1] = an;
        s_att.a_pad[2] = -ad;
        s_att.a_valid  = true;
    }
    (void)s_ins.getRPY(s_att.roll, s_att.pitch, s_att.yaw);
    s_att.hz = (float)s_ins.getEpochRateHz();
    if (s_ins.getMode() == TriSenseINSMode::Full) s_flags |= DAUCUS_FL_INS_FULL;
    else s_flags &= (uint16_t)~DAUCUS_FL_INS_FULL;
#else
    if (in_flight != was_in_flight) {
        if (in_flight) s_fusion.setMaxGains(0.0f, 0.0f);
        else           s_fusion.setMaxGains(0.1f, 0.05f);
    }
    was_in_flight = in_flight;
    s_att.fresh = s_fusion.update();
    if (!s_att.fresh) return;
    s_fusion.getOrientationDegrees(s_att.roll, s_att.pitch, s_att.yaw);
    const float yaw = (90.0f - s_att.yaw) * (float)DEG_TO_RAD;
    const float pit = s_att.pitch * (float)DEG_TO_RAD;
    const float rol = s_att.roll  * (float)DEG_TO_RAD;
    const float cy = cosf(yaw), sy = sinf(yaw), cp = cosf(pit), sp = sinf(pit), cr = cosf(rol), sr = sinf(rol);
    s_att.R[0][0] = cy*cp; s_att.R[0][1] = cy*sp*sr - sy*cr; s_att.R[0][2] = cy*sp*cr + sy*sr;
    s_att.R[1][0] = sy*cp; s_att.R[1][1] = sy*sp*sr + cy*cr; s_att.R[1][2] = sy*sp*cr - cy*sr;
    s_att.R[2][0] = -sp;   s_att.R[2][1] = cp*sr;            s_att.R[2][2] = cp*cr;
    quat_from_matrix(s_att.R, s_att.q);
    float ab[3];
    s_fusion.getLinearAcceleration(ab[0], ab[1], ab[2], ACCEL_UNIT_MS2);
    for (uint8_t i = 0; i < 3; i++)
        s_att.a_pad[i] = s_att.R[i][0]*ab[0] + s_att.R[i][1]*ab[1] + s_att.R[i][2]*ab[2];
    s_att.a_valid       = true;
    s_att.w_body_dps[0] = (float)s_fusion.lastGx;
    s_att.w_body_dps[1] = (float)s_fusion.lastGy;
    s_att.w_body_dps[2] = (float)s_fusion.lastGz;
    s_att.w_abs_dps     = fabsf(s_att.w_body_dps[0]) + fabsf(s_att.w_body_dps[1]) + fabsf(s_att.w_body_dps[2]);
    s_att.hz            = s_fusion.getActualFusionHz();
#endif
}

static void estimator_fuse_baro(float pressure_pa, float accel_g)
{
    if (!s_have_pad_ref) return;
    const float h = baro_height_m(pressure_pa);
    if (!isfinite(h) || h < -500.0f || h > 25000.0f) return;

    // Inflate variance during high-G motor burn (static port disturbance)
    const float sigma = (accel_g > 3.0f) ? 4.0f : 0.45f;
    const float R = sigma * sigma;
    if (daucus_kf_correct(&s_kz, 0, h, R, 5.0f)) {
        s_baro_rejects = 0;
    } else if (++s_baro_rejects >= 35u) {
        daucus_kf_correct(&s_kz, 0, h, R * 4.0f, 0.0f);
        s_baro_rejects = 0;
    }
}

static void estimator_fuse_gps(const GpsFix &g, float accel_g, uint32_t now_ms)
{
    if (!g.valid || g.fix < 2 || g.sats < 4) return;
    if (g.t_ms == s_last_gps_ms) return;
    s_last_gps_ms = g.t_ms;

    if (!s_have_origin) {
        if (PRM(PAD_LAT_DEG) != 0.0f || PRM(PAD_LON_DEG) != 0.0f) {
            estimator_set_origin((int32_t)lrintf(PRM(PAD_LAT_DEG) * 1e7f),
                                 (int32_t)lrintf(PRM(PAD_LON_DEG) * 1e7f));
        } else {
            estimator_set_origin(g.lat_1e7, g.lon_1e7);
        }
    }

    const float dt_age = (PRM(GPS_LATENCY_MS) + (float)(uint32_t)(now_ms - g.t_ms)) * 1e-3f;
    const float age_c  = (dt_age > 0.0f && dt_age < 0.8f) ? dt_age : 0.06f;

    // Feed INSlib too so its 15-state filter & WMM stay locked
#if DAUCUS_USE_INSLIB
    TriSenseGnssFix gf;
    gf.latDeg   = (double)g.lat_1e7 * 1e-7;
    gf.lonDeg   = (double)g.lon_1e7 * 1e-7;
    gf.altMslM  = g.alt_msl_m;
    gf.hdop     = (float)g.hdop_x10 * 0.1f;
    gf.sats     = g.sats;
    gf.velN     = g.vel_n;
    gf.velE     = g.vel_e;
    gf.ageMs    = (uint32_t)(now_ms - g.t_ms);
    s_ins.feedGnss(gf);
#endif

    // Local tangent-plane position (m East, m North)
    const float dlat = (float)(g.lat_1e7 - s_origin_lat) * 1e-7f * (float)DEG_TO_RAD;
    const float dlon = (float)(g.lon_1e7 - s_origin_lon) * 1e-7f * (float)DEG_TO_RAD;
    float px_m = dlon * s_m_per_rad_lon;
    float py_m = dlat * s_m_per_rad_lat;

    // Forward-propagate delayed fix using current filter velocity
    px_m += s_kx.x[1] * age_c;
    py_m += s_ky.x[1] * age_c;

    float hdop = (float)g.hdop_x10 * 0.1f;
    if (hdop < 0.8f) hdop = 0.8f;
    float acc_mult = (accel_g > 2.5f) ? (1.0f + 0.5f * (accel_g - 2.5f)) : 1.0f;
    if (acc_mult > 6.0f) acc_mult = 6.0f;

    const float sig_p = fmaxf(1.5f, 2.2f * hdop) * acc_mult;
    const float sig_v = fmaxf(0.3f, 0.35f * hdop) * acc_mult;

    const int okx = daucus_kf_correct(&s_kx, 0, px_m, sig_p * sig_p, 4.5f);
    const int oky = daucus_kf_correct(&s_ky, 0, py_m, sig_p * sig_p, 4.5f);
    (void)daucus_kf_correct(&s_kx, 1, g.vel_e, sig_v * sig_v, 4.5f);
    (void)daucus_kf_correct(&s_ky, 1, g.vel_n, sig_v * sig_v, 4.5f);

    if (okx && oky) {
        s_gps_rejects = 0;
    } else if (++s_gps_rejects >= 5u) {
        // Re-anchor horizontal filter if it drifted far from GPS
        daucus_kf_correct(&s_kx, 0, px_m, sig_p * sig_p * 4.0f, 0.0f);
        daucus_kf_correct(&s_ky, 0, py_m, sig_p * sig_p * 4.0f, 0.0f);
        s_gps_rejects = 0;
    }
}

// =====================================================================
//  7. OPTIONAL I2C EXPERIMENT BOARD MASTER (0x42)
// =====================================================================
static bool exp_send_cmd(daucus_exp_cmd_id_t cmd, uint8_t arg0, uint8_t arg1, uint32_t now_ms)
{
    daucus_exp_cmd_t c;
    memset(&c, 0, sizeof(c));
    c.cmd          = (uint8_t)cmd;
    c.flight_state = (uint8_t)s_state;
    c.arg0         = arg0;
    c.arg1         = arg1;
    c.seq          = (cmd == DAUCUS_EXP_CMD_SYNC) ? s_exp_cmd_seq : ++s_exp_cmd_seq;
    c.t_flight_ms  = (s_launch_ms != 0 && s_state >= DAUCUS_ST_ASCENT && s_state <= DAUCUS_ST_LANDED)
                         ? (uint32_t)(now_ms - s_launch_ms) : now_ms;
    daucus_exp_cmd_seal(&c);

    Wire.beginTransmission(DAUCUS_EXP_I2C_ADDR);
    Wire.write((const uint8_t *)&c, sizeof(c));
    return Wire.endTransmission() == 0;
}

static void exp_poll(uint32_t now_ms)
{
    static uint32_t last_ms = 0;
    // Probe every 1000 ms if absent, poll at 20 Hz (50 ms) when connected
    const uint32_t interval = s_exp_present ? 50u : 1000u;
    if ((uint32_t)(now_ms - last_ms) < interval) return;
    last_ms = now_ms;

    if (!exp_send_cmd(DAUCUS_EXP_CMD_SYNC, 0, 0, now_ms)) {
        if (++s_exp_fails >= 3u) {
            s_exp_present = false;
            s_flags &= (uint16_t)~(DAUCUS_FL_EXP_OK | DAUCUS_FL_EXP_REC);
        }
        return;
    }

    const size_t want = sizeof(daucus_exp_status_t);
    const size_t got  = Wire.requestFrom((uint8_t)DAUCUS_EXP_I2C_ADDR, (size_t)want, true);
    if (got != want) {
        if (++s_exp_fails >= 3u) {
            s_exp_present = false;
            s_flags &= (uint16_t)~(DAUCUS_FL_EXP_OK | DAUCUS_FL_EXP_REC);
        }
        return;
    }

    daucus_exp_status_t st;
    uint8_t *dst = (uint8_t *)&st;
    for (size_t i = 0; i < want; i++) dst[i] = (uint8_t)Wire.read();

    if (daucus_exp_status_valid(&st)) {
        s_exp_st      = st;
        s_exp_present = true;
        s_exp_fails   = 0;
        s_flags |= DAUCUS_FL_EXP_OK;
        if (st.flags & DAUCUS_EXP_FL_RECORDING) s_flags |= DAUCUS_FL_EXP_REC;
        else                                    s_flags &= (uint16_t)~DAUCUS_FL_EXP_REC;

        // Keep the board's ADC gain / rate equal to exp.gain_code / exp.rate_code
        static uint32_t last_cfg_ms = 0;
        const uint8_t g = (uint8_t)lrintf(PRM(EXP_GAIN_CODE));
        const uint8_t d = (uint8_t)lrintf(PRM(EXP_RATE_CODE));
        if ((st.gain_code != g || st.rate_code != d) && !(st.flags & DAUCUS_EXP_FL_RECORDING) &&
            (uint32_t)(now_ms - last_cfg_ms) >= 1000u) {
            last_cfg_ms = now_ms;
            exp_send_cmd(DAUCUS_EXP_CMD_CONFIG, g, d, now_ms);
        }
    }
}

/** Channel with the strongest flutter (0 when the board is not connected). */
static void exp_peak_channel(uint16_t *rms_uv, uint16_t *freq_x10)
{
    uint16_t rms = 0, f = 0;
    for (int i = 0; s_exp_present && i < 3; i++) {
        if (s_exp_st.rms_uv[i] >= rms) {
            rms = s_exp_st.rms_uv[i];
            f   = s_exp_st.freq_hz_x10[i];
        }
    }
    *rms_uv   = rms;
    *freq_x10 = f;
}

// =====================================================================
//  8. FLIGHT STATE MACHINE
// =====================================================================
static void enter_state(daucus_state_t next, uint32_t now_ms)
{
    if (next == s_state) return;
    s_state = next;

    switch (next) {
    case DAUCUS_ST_IDLE:
        log_stop();
        if (s_exp_present && PRM(EXP_AUTO_REC) > 0.5f)
            exp_send_cmd(DAUCUS_EXP_CMD_STOP, 0, 0, now_ms);
        break;
    case DAUCUS_ST_ARMED:
        s_trh_was_in = (digitalRead(DAUCUS_PIN_TRH) == HIGH);
        s_flags &= (uint16_t)~DAUCUS_FL_APOGEE_TO;
        daucus_tvc_reset(&s_tvc);
        if (tvc_enabled()) tvc_center();
        servo_lock_parachute();
        estimator_set_pad_ref(s_pad_press_lpf, s_last_temp_c);
        daucus_apogee_reset(&s_apogee);
        s_hi_g_since_ms  = 0;
        s_quiet_since_ms = 0;
        // On the pad only the last 4 s are kept in RAM. Writing from ARM on would
        // fill the 1 MB partition in 4.5 min and leave no room for the flight.
        log_stop();
        if (log_start()) s_log_hold = true;
        else             s_usb.println("WARN LOG not recording: flash full or missing FS partition");
        if (s_exp_present && PRM(EXP_AUTO_REC) > 0.5f) {
            exp_send_cmd(DAUCUS_EXP_CMD_TARE, 0, 0, now_ms);
            exp_send_cmd(DAUCUS_EXP_CMD_START, 0, 0, now_ms);
        }
        buzz_start(4000, 120);
        break;
    case DAUCUS_ST_ASCENT:
        s_launch_ms = now_ms;
        daucus_tvc_reset(&s_tvc);
        daucus_apogee_reset(&s_apogee);
        if (!s_logging) (void)log_start();
        s_log_hold = false;
        if (s_exp_present && PRM(EXP_AUTO_REC) > 0.5f && !(s_flags & DAUCUS_FL_EXP_REC))
            exp_send_cmd(DAUCUS_EXP_CMD_START, 0, 0, now_ms);
        break;
    case DAUCUS_ST_APOGEE:
        s_apogee_ms = now_ms;
        daucus_tvc_reset(&s_tvc);
        if (tvc_enabled()) tvc_center();
        servo_deploy_parachute(now_ms);
        break;
    case DAUCUS_ST_DESCENT:
        s_quiet_since_ms = 0;
        break;
    case DAUCUS_ST_LANDED:
        s_landed_ms = now_ms;
        s_last_beacon_ms = now_ms;
        if (s_exp_present && PRM(EXP_AUTO_REC) > 0.5f)
            exp_send_cmd(DAUCUS_EXP_CMD_STOP, 0, 0, now_ms);
        break;
    case DAUCUS_ST_TEST:
        log_stop();
        daucus_tvc_reset(&s_tvc);
        s_tvc_circle_on = false;
        if (tvc_enabled()) tvc_center();
        break;
    default:
        break;
    }
}

static void flight_sm_step(float accel_g, uint32_t now_ms)
{
    const bool trh_in = (digitalRead(DAUCUS_PIN_TRH) == HIGH);
    if (trh_in) s_flags |= DAUCUS_FL_TRH_IN;
    else        s_flags &= (uint16_t)~DAUCUS_FL_TRH_IN;

    const float alt_m = s_kz.x[0];
    const float vz    = s_kz.x[1];
    const int trh_mode = (int)lrintf(PRM(TRH_MODE));

    // RBF mode (trh_mode == 2): pulling pin out while IDLE automatically ARMs
    if (s_state == DAUCUS_ST_IDLE && trh_mode == 2) {
        if (s_trh_was_in && !trh_in && (s_flags & DAUCUS_FL_IMU_OK) && (s_flags & DAUCUS_FL_BARO_OK)) {
            enter_state(DAUCUS_ST_ARMED, now_ms);
            return;
        }
        s_trh_was_in = trh_in;
    }

    switch (s_state) {
    case DAUCUS_ST_ARMED: {
        // Detect liftoff by high acceleration, altitude climb, or pulled breakwire
        const bool g_trig = (accel_g >= PRM(LAUNCH_G));
        if (g_trig) {
            if (s_hi_g_since_ms == 0) s_hi_g_since_ms = now_ms ? now_ms : 1u;
        } else {
            s_hi_g_since_ms = 0;
        }
        const bool g_confirmed   = (s_hi_g_since_ms != 0 && (uint32_t)(now_ms - s_hi_g_since_ms) >= 60u);
        const bool alt_confirmed = (alt_m >= PRM(LAUNCH_ALT_M) && vz >= 3.0f);
        const bool trh_pulled    = (trh_mode == 1 && s_trh_was_in && !trh_in && accel_g > 1.6f);
        if (g_confirmed || alt_confirmed || trh_pulled) {
            s_hi_g_since_ms = 0;
            enter_state(DAUCUS_ST_ASCENT, now_ms);
        }
        break;
    }

    case DAUCUS_ST_ASCENT: {
        const float t_flt = (float)(uint32_t)(now_ms - s_launch_ms) * 1e-3f;
        daucus_apogee_cfg_t cfg;
        cfg.min_time_s    = PRM(APOGEE_MIN_S);
        cfg.min_alt_m     = PRM(APOGEE_MIN_ALT);
        cfg.drop_m        = PRM(APOGEE_DROP_M);
        cfg.vz_thresh_mps = PRM(APOGEE_VZ_MPS);
        cfg.hold_ms       = (uint32_t)lrintf(PRM(APOGEE_HOLD_MS));
        cfg.backup_s      = PRM(APOGEE_BACKUP_S);

        const daucus_apogee_reason_t r = daucus_apogee_step(&s_apogee, &cfg, alt_m, vz, accel_g, t_flt, now_ms);
        if (r != DAUCUS_APOGEE_NONE) {
            if (r == DAUCUS_APOGEE_TIMEOUT) s_flags |= DAUCUS_FL_APOGEE_TO;
            enter_state(DAUCUS_ST_APOGEE, now_ms);
        }
        break;
    }

    case DAUCUS_ST_APOGEE:
        if ((uint32_t)(now_ms - s_apogee_ms) >= 500u)
            enter_state(DAUCUS_ST_DESCENT, now_ms);
        break;

    case DAUCUS_ST_DESCENT: {
        const bool still = (fabsf(vz) < 0.7f && fabsf(accel_g - 1.0f) < 0.15f && s_att.w_abs_dps < 8.0f);
        if (still) {
            if (s_quiet_since_ms == 0) s_quiet_since_ms = now_ms ? now_ms : 1u;
            if ((uint32_t)(now_ms - s_quiet_since_ms) >= (uint32_t)(PRM(LANDED_HOLD_S) * 1000.0f)) {
                enter_state(DAUCUS_ST_LANDED, now_ms);
            }
        } else {
            s_quiet_since_ms = 0;
        }
        break;
    }

    case DAUCUS_ST_LANDED:
        // Keep logging 10 s after landing, then cleanly close file
        if (s_logging && (uint32_t)(now_ms - s_landed_ms) >= 10000u)
            log_stop();
        break;

    default:
        break;
    }
}

// =====================================================================
//  9. USB DIAGNOSTIC PROTOCOL (Daidalos-style JSON lines + CLI)
// =====================================================================
static void usb_handle_cmd(char *line)
{
    while (*line == ' ' || *line == '\t') line++;
    if (!*line) return;

    char *cmd = strtok(line, " \t\r\n");
    char *a1  = strtok(nullptr, " \t\r\n");
    char *a2  = strtok(nullptr, " \t\r\n");
    char *a3  = strtok(nullptr, " \t\r\n");
    if (!cmd) return;

    if (!strcmp(cmd, "PING")) {
        s_usb.printf("OK PONG Daucus_FC fw=%d\n", DAUCUS_FW_VERSION);
        return;
    }
    if (!strcmp(cmd, "ARM")) {
        if (s_state != DAUCUS_ST_IDLE && s_state != DAUCUS_ST_LANDED) {
            s_usb.println("ERR ARM only from IDLE/LANDED");
            return;
        }
        if (!(s_flags & DAUCUS_FL_IMU_OK) || !(s_flags & DAUCUS_FL_BARO_OK)) {
            s_usb.println("ERR ARM IMU/baro not OK");
            return;
        }
        enter_state(DAUCUS_ST_ARMED, millis());
        s_usb.println("OK ARMED");
        return;
    }
    // Nothing below may disturb the estimator, servos or flash during a flight
    if (state_in_flight() && (!strcmp(cmd, "ZERO") || !strcmp(cmd, "RESET_KF") ||
        (!strcmp(cmd, "PARAM") && a1 && strcmp(a1, "LIST")))) {
        s_usb.println("ERR not allowed in flight");
        return;
    }
    if (!strcmp(cmd, "DISARM")) {
        enter_state(DAUCUS_ST_IDLE, millis());
        s_usb.println("OK IDLE");
        return;
    }
    if (!strcmp(cmd, "TEST")) {
        const int on = a1 ? atoi(a1) : 1;
        if (on && (s_state == DAUCUS_ST_IDLE || s_state == DAUCUS_ST_LANDED || s_state == DAUCUS_ST_ERROR)) {
            enter_state(DAUCUS_ST_TEST, millis());
            s_usb.println("OK TEST 1");
        } else if (!on && s_state == DAUCUS_ST_TEST) {
            enter_state(DAUCUS_ST_IDLE, millis());
            s_usb.println("OK TEST 0");
        } else {
            s_usb.println("ERR TEST invalid state");
        }
        return;
    }
    if (!strcmp(cmd, "ZERO")) {
        estimator_set_pad_ref(s_pad_press_lpf, s_last_temp_c);
        daucus_apogee_reset(&s_apogee);
        s_usb.println("OK ZERO");
        return;
    }
    if (!strcmp(cmd, "RESET_KF")) {
        estimator_reset();
#if DAUCUS_USE_INSLIB
        s_ins.reset();
#endif
        s_usb.println("OK RESET_KF");
        return;
    }
    if (!strcmp(cmd, "RAW")) {
        s_raw_stream = (a1 && atoi(a1) != 0);
        s_usb.printf("OK RAW %d\n", s_raw_stream ? 1 : 0);
        return;
    }
    if (!strcmp(cmd, "CAL") && a1 && !strcmp(a1, "GYRO")) {
        if (s_state != DAUCUS_ST_IDLE && s_state != DAUCUS_ST_TEST) {
            s_usb.println("ERR CAL only in IDLE/TEST");
            return;
        }
        float prev[3];
        s_sensor.imu.getGyroOffset(prev[0], prev[1], prev[2]);
        s_sensor.autoCalibrateGyro(1000);
        if (gyro_offset_sane()) {
            float o[3];
            s_sensor.imu.getGyroOffset(o[0], o[1], o[2]);
            daucus_param_set(&s_params, DAUCUS_P_IMU_GYR_OFF_X, o[0]);
            daucus_param_set(&s_params, DAUCUS_P_IMU_GYR_OFF_Y, o[1]);
            daucus_param_set(&s_params, DAUCUS_P_IMU_GYR_OFF_Z, o[2]);
            params_save();
#if DAUCUS_USE_INSLIB
            s_ins.reset();
#endif
            s_usb.printf("OK CAL GYRO %.3f %.3f %.3f\n", (double)o[0], (double)o[1], (double)o[2]);
        } else {
            s_sensor.imu.setGyroOffset(prev[0], prev[1], prev[2]);
            s_usb.println("ERR CAL GYRO moved/out-of-range");
        }
        return;
    }
    if (!strcmp(cmd, "SERVO")) {
        if (s_state != DAUCUS_ST_TEST) {
            s_usb.println("ERR SERVO requires TEST mode");
            return;
        }
        if (a1 && !strcmp(a1, "LOCK")) {
            servo_lock_parachute();
            s_usb.println("OK SERVO LOCK");
        } else if (a1 && !strcmp(a1, "DEPLOY")) {
            servo_deploy_parachute(millis());
            s_usb.println("OK SERVO DEPLOY");
        } else if (a1 && a2) {
            const int ch = atoi(a1);
            const int us = atoi(a2);
            if (ch < 1 || ch > 4 || us < 500 || us > 2500) {
                s_usb.println("ERR SERVO range");
            } else {
                s_tvc_circle_on = false;
                servo_write_ch((uint8_t)ch, (uint16_t)us);
                s_usb.printf("OK SERVO %d %d\n", ch, us);
            }
        } else {
            s_usb.println("ERR SERVO syntax");
        }
        return;
    }
    if (!strcmp(cmd, "TVC")) {
        if (s_state != DAUCUS_ST_TEST) {
            s_usb.println("ERR TVC requires TEST mode");
            return;
        }
        if (a1 && !strcmp(a1, "CENTER")) {
            s_tvc_circle_on = false;
            tvc_apply_deg(0.0f, 0.0f);
            s_usb.println("OK TVC CENTER");
        } else if (a1 && !strcmp(a1, "CIRCLE")) {
            s_tvc_circle_t0 = millis();
            s_tvc_circle_on = true;
            s_usb.println("OK TVC CIRCLE");
        } else if (a1 && a2) {
            s_tvc_circle_on = false;
            tvc_apply_deg((float)atof(a1), (float)atof(a2));
            s_usb.printf("OK TVC %.2f %.2f\n", (double)s_tvc.cmd_x_deg, (double)s_tvc.cmd_y_deg);
        } else {
            s_usb.println("ERR TVC syntax");
        }
        return;
    }
    if (!strcmp(cmd, "BUZZ")) {
        buzz_start(4000, 200);
        s_usb.println("OK BUZZ");
        return;
    }
    if (!strcmp(cmd, "RGB") && a1 && a2 && a3) {
        s_rgb_override = true;
        s_rgb_ov_until = millis() + 3000u;
        rgb_set((uint8_t)atoi(a1), (uint8_t)atoi(a2), (uint8_t)atoi(a3));
        s_usb.println("OK RGB");
        return;
    }
    // Experiment board bridge commands
    if (!strcmp(cmd, "EXP") && a1) {
        if (!s_exp_present) {
            s_usb.println("ERR EXP not connected on I2C 0x42");
            return;
        }
        const uint32_t now = millis();
        if (!strcmp(a1, "START")) {
            exp_send_cmd(DAUCUS_EXP_CMD_START, 0, 0, now);
            s_usb.println("OK EXP START");
        } else if (!strcmp(a1, "STOP")) {
            exp_send_cmd(DAUCUS_EXP_CMD_STOP, 0, 0, now);
            s_usb.println("OK EXP STOP");
        } else if (!strcmp(a1, "TARE")) {
            exp_send_cmd(DAUCUS_EXP_CMD_TARE, 0, 0, now);
            s_usb.println("OK EXP TARE");
        } else if (!strcmp(a1, "ERASE")) {
            if (s_exp_st.flags & DAUCUS_EXP_FL_RECORDING) {
                s_usb.println("ERR EXP stop recording first");
            } else {
                exp_send_cmd(DAUCUS_EXP_CMD_ERASE, 0, 0, now);
                s_usb.println("OK EXP ERASE");
            }
        } else if (!strcmp(a1, "CFG") && a2 && a3) {
            const uint8_t g = (uint8_t)atoi(a2);
            const uint8_t r = (uint8_t)atoi(a3);
            daucus_param_set(&s_params, DAUCUS_P_EXP_GAIN_CODE, (float)(g & 0x07u));
            daucus_param_set(&s_params, DAUCUS_P_EXP_RATE_CODE, (float)(r & 0x07u));
            exp_send_cmd(DAUCUS_EXP_CMD_CONFIG, g, r, now);
            s_usb.printf("OK EXP CFG %u %u\n", (unsigned)g, (unsigned)r);
        } else {
            s_usb.println("ERR EXP unknown subcommand");
        }
        return;
    }
    // Parameters
    if (!strcmp(cmd, "PARAM") && a1) {
        if (!strcmp(a1, "LIST")) {
            for (int i = 0; i < DAUCUS_PARAM_COUNT; i++) {
                const daucus_param_meta_t &m = DAUCUS_PARAM_META[i];
                s_usb.printf("P %s %.6g %.6g %.6g %.6g\n",
                              m.key, (double)s_params.v[i], (double)m.def_val,
                              (double)m.min_val, (double)m.max_val);
            }
            s_usb.println("P END");
        } else if (!strcmp(a1, "SET") && a2 && a3) {
            const int id = daucus_param_find(a2);
            if (id < 0) { s_usb.println("ERR PARAM unknown key"); return; }
            const bool remap = (id == DAUCUS_P_SRV_PIN || id == DAUCUS_P_TVC_ENABLE);
            if (remap && s_state == DAUCUS_ST_ARMED) {
                s_usb.println("ERR PARAM disarm before changing servo pins");
                return;
            }
            daucus_param_set(&s_params, id, (float)atof(a3));
            imu_cal_apply();
            if (remap) actuators_begin();
            s_usb.printf("OK PARAM %s=%.6g\n", DAUCUS_PARAM_META[id].key, (double)s_params.v[id]);
        } else if (!strcmp(a1, "SAVE")) {
            if (params_save()) s_usb.println("OK PARAM SAVED");
            else               s_usb.println("ERR PARAM SAVE failed (check Flash FS size)");
        } else if (!strcmp(a1, "DEFAULT")) {
            if (s_state == DAUCUS_ST_ARMED) { s_usb.println("ERR PARAM disarm first"); return; }
            daucus_params_defaults(&s_params);
            imu_cal_apply();
            actuators_begin();
            params_save();
            s_usb.println("OK PARAM DEFAULT");
        } else {
            s_usb.println("ERR PARAM syntax");
        }
        return;
    }
    // LittleFS Flight Logs
    if (!strcmp(cmd, "LOG") && a1) {
        if (!s_fs_ok) { s_usb.println("ERR LOG no LittleFS partition"); return; }
        if (!strcmp(a1, "LIST")) {
            if (!s_logging) fs_refresh();
            s_usb.printf("LOGINFO {\"used_kb\":%lu,\"total_kb\":%lu,\"rec_sz\":%u}\n",
                          (unsigned long)(s_fs_used / 1024u),
                          (unsigned long)(s_fs_total / 1024u),
                          (unsigned)sizeof(daucus_log_rec_t));
            Dir dir = LittleFS.openDir("/");
            while (dir.next()) {
                const String nm = dir.fileName();
                if (nm.startsWith("flt_") && nm.endsWith(".bin")) {
                    const uint32_t sz = dir.fileSize();
                    s_usb.printf("LOGFILE %s %lu %lu\n",
                                  nm.c_str(), (unsigned long)sz,
                                  (unsigned long)(sz / sizeof(daucus_log_rec_t)));
                }
            }
            s_usb.println("LOGLIST END");
        } else if (!strcmp(a1, "DUMP") && a2) {
            if (s_logging) { s_usb.println("ERR LOG active"); return; }
            char path[32];
            if (a2[0] == '/') snprintf(path, sizeof(path), "%s", a2);
            else              snprintf(path, sizeof(path), "/%s", a2);
            s_dump_file = LittleFS.open(path, "r");
            if (!s_dump_file) { s_usb.println("ERR LOG file not found"); return; }
            s_dump_active = true;
            s_usb.printf("LOGBEGIN %s %lu\n", a2,
                          (unsigned long)(s_dump_file.size() / sizeof(daucus_log_rec_t)));
        } else if (!strcmp(a1, "STOP")) {
            if (s_dump_active) {
                s_dump_file.close();
                s_dump_active = false;
                s_usb.println("LOGEND ABORT");
            }
        } else if (!strcmp(a1, "ERASE")) {
            if (s_logging || (s_state != DAUCUS_ST_IDLE && s_state != DAUCUS_ST_TEST && s_state != DAUCUS_ST_LANDED)) {
                s_usb.println("ERR LOG ERASE only when IDLE/TEST");
                return;
            }
            int removed = 0;
            bool again  = true;
            while (again) {              // reopen after each removal: never iterate a changing dir
                again = false;
                Dir dir = LittleFS.openDir("/");
                while (dir.next()) {
                    const String nm = dir.fileName();
                    if (!nm.startsWith("flt_") || !nm.endsWith(".bin")) continue;
                    char path[32];
                    snprintf(path, sizeof(path), "/%s", nm.c_str());
                    if (LittleFS.remove(path)) { removed++; again = true; }
                    break;
                }
            }
            fs_refresh();
            s_usb.printf("OK LOG ERASE %d\n", removed);
        } else {
            s_usb.println("ERR LOG syntax");
        }
        return;
    }

    s_usb.printf("ERR unknown '%s'\n", cmd);
}

static void usb_poll_rx(void)
{
    static char buf[160];
    static uint8_t n = 0;
    while (Serial.available()) {
        const char c = (char)Serial.read();
        if (c == '\r' || c == '\n') {
            if (n > 0) {
                buf[n] = '\0';
                usb_handle_cmd(buf);
                n = 0;
            }
        } else if (n < sizeof(buf) - 1u) {
            buf[n++] = c;
        } else {
            n = 0;
        }
    }
}

static void usb_service_dump(void)
{
    if (!s_dump_active || !Serial) return;
    static const char hx[] = "0123456789abcdef";
    for (int burst = 0; burst < 6 && s_usb.room() > 1024u; burst++) {
        daucus_log_rec_t r;
        if (s_dump_file.read((uint8_t *)&r, sizeof(r)) != sizeof(r)) {
            s_dump_file.close();
            s_dump_active = false;
            s_usb.println("LOGEND OK");
            return;
        }
        char line[160];
        int k = 0;
        line[k++] = 'D';
        line[k++] = ' ';
        const uint8_t *b = (const uint8_t *)&r;
        for (size_t i = 0; i < sizeof(r); i++) {
            line[k++] = hx[b[i] >> 4];
            line[k++] = hx[b[i] & 0x0F];
        }
        line[k++] = '\n';
        s_usb.write((const uint8_t *)line, (size_t)k);
    }
}

static void usb_emit_telemetry(uint32_t now_ms, float acc_g)
{
    static uint32_t last_ms = 0;
    static uint8_t  slot    = 0;
    if (!Serial || s_dump_active) return;
    if ((uint32_t)(now_ms - last_ms) < 50u) return; // 20 Hz total
    if (s_usb.room() < 2048u) return; // PC is not reading: skip, never block
    last_ms = now_ms;

    // Rotate S (10 Hz) and E (5-10 Hz) + optional R (20 Hz when calibrating)
    if (s_raw_stream) {
        float ax = 0, ay = 0, az = 0, gx = 0, gy = 0, gz = 0;
#if DAUCUS_USE_INSLIB
        const ins_measurements_t &m = s_ins.lastMeasurements();
        const float k_a = 1.0f / 9.80665f;
        ax =  m.acc.data[0] * k_a;
        ay = -m.acc.data[1] * k_a;
        az = -m.acc.data[2] * k_a;
        float wr = 0, wp = 0, wy = 0;
        if (s_ins.getAngularRate(wr, wp, wy)) { gx = wr; gy = -wp; gz = -wy; }
#else
        ax = (float)s_fusion.lastAx; ay = (float)s_fusion.lastAy; az = (float)s_fusion.lastAz;
        gx = (float)s_fusion.lastGx; gy = (float)s_fusion.lastGy; gz = (float)s_fusion.lastGz;
#endif
        const float sx = PRM(IMU_ACC_SCL_X) != 0.0f ? PRM(IMU_ACC_SCL_X) : 1.0f;
        const float sy = PRM(IMU_ACC_SCL_Y) != 0.0f ? PRM(IMU_ACC_SCL_Y) : 1.0f;
        const float sz = PRM(IMU_ACC_SCL_Z) != 0.0f ? PRM(IMU_ACC_SCL_Z) : 1.0f;
        const float rx = ax / sx + PRM(IMU_ACC_OFF_X);
        const float ry = ay / sy + PRM(IMU_ACC_OFF_Y);
        const float rz = az / sz + PRM(IMU_ACC_OFF_Z);
        float goff[3];
        s_sensor.imu.getGyroOffset(goff[0], goff[1], goff[2]);
        s_usb.printf(
            "R {\"t\":%lu,\"acc\":[%.4f,%.4f,%.4f],\"accr\":[%.5f,%.5f,%.5f],"
            "\"gyr\":[%.3f,%.3f,%.3f],\"mag\":[%.2f,%.2f,%.2f],"
            "\"p\":%.1f,\"temp\":%.2f,\"goff\":[%.3f,%.3f,%.3f]}\n",
            (unsigned long)now_ms,
            (double)ax, (double)ay, (double)az,
            (double)rx, (double)ry, (double)rz,
            (double)gx, (double)gy, (double)gz,
            (double)s_sensor.mag.x, (double)s_sensor.mag.y, (double)s_sensor.mag.z,
            (double)s_last_pressure, (double)s_last_temp_c,
            (double)goff[0], (double)goff[1], (double)goff[2]);
    }

    if ((slot++ & 1u) == 0u) {
        const uint32_t flt_ms = (s_launch_ms != 0 && s_state >= DAUCUS_ST_ASCENT && s_state <= DAUCUS_ST_LANDED)
                                    ? (uint32_t)(now_ms - s_launch_ms) : 0u;
        s_usb.printf(
            "S {\"t\":%lu,\"tf\":%lu,\"fw\":%d,\"st\":%u,\"fl\":%u,"
            "\"p\":[%.2f,%.2f,%.2f],\"v\":[%.2f,%.2f,%.2f],\"a\":[%.2f,%.2f,%.2f],"
            "\"q\":[%.4f,%.4f,%.4f,%.4f],\"rpy\":[%.1f,%.1f,%.1f],"
            "\"maxh\":%.2f,\"ag\":%.2f,\"bp\":%.1f,\"temp\":%.1f,\"hz\":%.0f,"
            "\"gps\":[%ld,%ld,%.1f,%u,%u,%.1f],"
            "\"srv\":[%u,%u,%d,%u],\"tvc\":[%.2f,%.2f,%u,%d],\"trh\":%d,"
            "\"lora\":[%d,%lu],\"fs\":[%d,%lu,%lu,%u,%lu]}\n",
            (unsigned long)now_ms, (unsigned long)flt_ms, DAUCUS_FW_VERSION,
            (unsigned)s_state, (unsigned)s_flags,
            (double)s_kx.x[0], (double)s_ky.x[0], (double)s_kz.x[0],
            (double)s_kx.x[1], (double)s_ky.x[1], (double)s_kz.x[1],
            (double)s_att.a_pad[0], (double)s_att.a_pad[1], (double)s_att.a_pad[2],
            (double)s_att.q[0], (double)s_att.q[1], (double)s_att.q[2], (double)s_att.q[3],
            (double)s_att.roll, (double)s_att.pitch, (double)s_att.yaw,
            (double)s_apogee.max_alt_m, (double)acc_g,
            (double)s_last_pressure, (double)s_last_temp_c, (double)s_att.hz,
            (long)s_gps.lat_1e7, (long)s_gps.lon_1e7, (double)s_gps.alt_msl_m,
            (unsigned)s_gps.sats, (unsigned)s_gps.fix, (double)(s_gps.hdop_x10 * 0.1f),
            (unsigned)s_servo1_us, (unsigned)s_servo2_us, s_chute_deployed ? 1 : 0, (unsigned)s_chute_us,
            (double)s_tvc.cmd_x_deg, (double)s_tvc.cmd_y_deg, (unsigned)s_tvc.active, tvc_enabled() ? 1 : 0,
            (s_flags & DAUCUS_FL_TRH_IN) ? 1 : 0,
            s_lora_ok ? 1 : 0, (unsigned long)s_lora_tx_count,
            s_fs_ok ? 1 : 0, (unsigned long)(s_fs_used / 1024u),
            (unsigned long)(s_fs_total / 1024u),
            (unsigned)s_log_flight_id, (unsigned long)s_log_rec_count);
    } else {
        s_usb.printf(
            "E {\"t\":%lu,\"ok\":%d,\"fl\":%u,\"g\":%u,\"r\":%u,\"cm\":%u,\"hz\":%u,"
            "\"n\":%lu,\"kb\":[%u,%u],"
            "\"uv\":[%ld,%ld,%ld],\"rms\":[%u,%u,%u],\"pk\":[%u,%u,%u],\"f\":[%.1f,%.1f,%.1f]}\n",
            (unsigned long)now_ms, s_exp_present ? 1 : 0,
            (unsigned)s_exp_st.flags, (unsigned)s_exp_st.gain_code, (unsigned)s_exp_st.rate_code,
            (unsigned)s_exp_st.ch_mask, (unsigned)s_exp_st.sample_hz,
            (unsigned long)s_exp_st.samples_logged,
            (unsigned)s_exp_st.flash_used_kb, (unsigned)s_exp_st.flash_total_kb,
            (long)s_exp_st.ch_uv[0], (long)s_exp_st.ch_uv[1], (long)s_exp_st.ch_uv[2],
            (unsigned)s_exp_st.rms_uv[0], (unsigned)s_exp_st.rms_uv[1], (unsigned)s_exp_st.rms_uv[2],
            (unsigned)s_exp_st.peak_uv[0], (unsigned)s_exp_st.peak_uv[1], (unsigned)s_exp_st.peak_uv[2],
            (double)(s_exp_st.freq_hz_x10[0] * 0.1f),
            (double)(s_exp_st.freq_hz_x10[1] * 0.1f),
            (double)(s_exp_st.freq_hz_x10[2] * 0.1f));
    }
}

// =====================================================================
//  10. CORE 0 — SETUP & MAIN LOOP
// =====================================================================
void setup()
{
    Serial.begin(115200);
    pinMode(DAUCUS_PIN_TRH, INPUT);

    // Mount internal XIAO RP2350 LittleFS flash partition first so we know TVC/servo pin map
    s_fs_ok = LittleFS.begin();
    if (s_fs_ok) s_flags |= DAUCUS_FL_FLASH_OK;
    fs_refresh();
    params_load();
    daucus_tvc_reset(&s_tvc);

    // Center TVC gimbal (if enabled) and put parachute servos into locked position
    actuators_begin();
    rgb_set(40, 0, 60);

    // Initialize TriSensePro + INS
    const bool sens_ok = sensors_begin();

    // Capture initial pad barometer reference
    const float p_pa = s_sensor.readPressure();
    const float t_c  = s_sensor.readTemperature();
    if (p_pa > 30000.0f && p_pa < 120000.0f) {
        s_last_pressure = p_pa;
        s_pad_press_lpf = p_pa;
        s_last_temp_c   = t_c;
        estimator_set_pad_ref(p_pa, t_c);
    } else {
        estimator_reset();
    }

    s_trh_was_in = (digitalRead(DAUCUS_PIN_TRH) == HIGH);
    s_att_fresh_ms = millis();
    s_state = sens_ok ? DAUCUS_ST_IDLE : DAUCUS_ST_ERROR;
    buzz_start(sens_ok ? 4000 : 1200, sens_ok ? 120 : 400);

    // Release Core 1 (GPS + LoRa)
    s_core0_ready = true;
}

void loop()
{
    static uint32_t last_kf_us   = 0;
    static uint32_t last_baro_ms = 0;
    static uint32_t last_log_ms  = 0;
    static uint32_t last_tlm_ms  = 0;
    static uint16_t tlm_seq      = 0;

    const uint32_t now_ms = millis();
    const uint32_t now_us = micros();

    // 1. Update attitude & world-frame acceleration (200 Hz epochs)
    const bool in_flight = state_in_flight();
    attitude_step(in_flight);

    float kf_dt = 1.0f / (float)NAV_RATE_HZ;
    if (s_att.fresh) {
        s_att_fresh_ms = now_ms;
        if (s_state != DAUCUS_ST_ERROR) s_flags |= DAUCUS_FL_IMU_OK;
    }
    const bool imu_lost = (uint32_t)(now_ms - s_att_fresh_ms) > 250u;
    if (imu_lost) {
        // IMU stopped delivering: do not keep acting on its last sample. Altitude
        // and vz continue from the barometer alone, so apogee is still detected.
        s_flags &= (uint16_t)~DAUCUS_FL_IMU_OK;
        s_att.a_valid = false;
        const uint32_t el = (uint32_t)(now_us - last_kf_us);
        if (el >= 20000u) {
            last_kf_us = now_us;
            const float dt = fminf((float)el * 1e-6f, 0.1f);
            daucus_kf_predict(&s_kx, 0.0f, dt, DAUCUS_KF_NO_IMU_PSD, 0.0f);
            daucus_kf_predict(&s_ky, 0.0f, dt, DAUCUS_KF_NO_IMU_PSD, 0.0f);
            daucus_kf_predict(&s_kz, 0.0f, dt, DAUCUS_KF_NO_IMU_PSD, 0.0f);
        }
    } else if (s_att.fresh && s_att.a_valid) {
        kf_dt = (last_kf_us != 0) ? (float)(uint32_t)(now_us - last_kf_us) * 1e-6f
                                  : (1.0f / (float)NAV_RATE_HZ);
        last_kf_us = now_us;
        daucus_kf_predict(&s_kx, s_att.a_pad[0], kf_dt, 0.35f, 0.02f);
        daucus_kf_predict(&s_ky, s_att.a_pad[1], kf_dt, 0.35f, 0.02f);
        daucus_kf_predict(&s_kz, s_att.a_pad[2], kf_dt, 0.35f, 0.02f);
        daucus_kf_clamp_bias(&s_kx, 1.5f);
        daucus_kf_clamp_bias(&s_ky, 1.5f);
        daucus_kf_clamp_bias(&s_kz, 1.5f);

        // Pad ZUPT when stationary on ground
        if (!in_flight && fabsf(accel_mag_g() - 1.0f) < 0.05f && s_att.w_abs_dps < 2.5f) {
            daucus_kf_correct(&s_kx, 1, 0.0f, 0.04f, 0.0f);
            daucus_kf_correct(&s_ky, 1, 0.0f, 0.04f, 0.0f);
            daucus_kf_correct(&s_kz, 1, 0.0f, 0.04f, 0.0f);
        }
    }

    const float acc_g = accel_mag_g();

    // 1b. 200 Hz TVC attitude PID controller (when tvc.enable == 1)
    if (tvc_enabled()) {
        s_flags |= DAUCUS_FL_TVC_EN;
        if (s_att.fresh && s_state != DAUCUS_ST_TEST) {
            daucus_tvc_cfg_t tcfg;
            tcfg.kp           = PRM(TVC_KP);
            tcfg.ki           = PRM(TVC_KI);
            tcfg.kd           = PRM(TVC_KD);
            tcfg.max_deg      = PRM(TVC_MAX_DEG);
            tcfg.i_max_deg    = PRM(TVC_I_MAX_DEG);
            tcfg.min_g        = PRM(TVC_MIN_G);
            tcfg.target_x_deg = PRM(TVC_TARGET_X);
            tcfg.target_y_deg = PRM(TVC_TARGET_Y);
            tcfg.mount_mode   = (uint8_t)lrintf(PRM(MOUNT_MODE));
            daucus_tvc_step(&s_tvc, &tcfg, s_att.R, s_att.w_body_dps, acc_g,
                            (s_state == DAUCUS_ST_ASCENT) ? 1 : 0, kf_dt, now_ms);
            tvc_apply_deg(s_tvc.cmd_x_deg, s_tvc.cmd_y_deg);
        } else if (imu_lost && s_state != DAUCUS_ST_TEST) {
            daucus_tvc_reset(&s_tvc);    // no attitude: hold the nozzle straight
            tvc_center();
        }
        if (s_tvc.active) s_flags |= DAUCUS_FL_TVC_ACT;
        else              s_flags &= (uint16_t)~DAUCUS_FL_TVC_ACT;
    } else {
        s_flags &= (uint16_t)~(DAUCUS_FL_TVC_EN | DAUCUS_FL_TVC_ACT);
    }

    // 2. Barometer at 50 Hz
    if ((uint32_t)(now_ms - last_baro_ms) >= (1000u / BARO_RATE_HZ)) {
        last_baro_ms = now_ms;
        const float p_pa = s_sensor.readPressure();
        const float t_c  = s_sensor.readTemperature();
        if (p_pa > 30000.0f && p_pa < 120000.0f) {
            s_last_pressure = p_pa;
            s_last_temp_c   = t_c;
            if (s_pad_press_lpf < 30000.0f) s_pad_press_lpf = p_pa;
            if (!in_flight) s_pad_press_lpf += 0.02f * (p_pa - s_pad_press_lpf);
            s_flags |= DAUCUS_FL_BARO_OK;
            if (!s_have_pad_ref && now_ms > 2000u)
                estimator_set_pad_ref(p_pa, t_c);
            estimator_fuse_baro(p_pa, acc_g);
        } else {
            s_flags &= (uint16_t)~DAUCUS_FL_BARO_OK;
        }
    }

    // 3. Acquire latest LK76 GPS fix from Core 1
    GpsFix g;
    if (gps_acquire(&g)) {
        s_gps = g;
        const uint32_t t_gps = millis();  // Core 1 may have stamped the fix after now_ms
        if (g.valid && g.fix >= 2 && (uint32_t)(t_gps - g.t_ms) < 3000u) {
            s_flags |= DAUCUS_FL_GPS_FIX;
            estimator_fuse_gps(g, acc_g, t_gps);
        } else {
            s_flags &= (uint16_t)~DAUCUS_FL_GPS_FIX;
        }
    }

    // 4. Flight state machine & apogee parachute release
    flight_sm_step(acc_g, now_ms);
    servo_service(now_ms);

    // 5. Optional I2C Flutter Experiment board (0x42)
    exp_poll(now_ms);

    // 6. Publish LoRa telemetry snapshot to Core 1 (20 Hz -> Core 1 paces TX rate)
    if (s_lora_ok) s_flags |= DAUCUS_FL_LORA_OK;
    else           s_flags &= (uint16_t)~DAUCUS_FL_LORA_OK;

    if ((uint32_t)(now_ms - last_tlm_ms) >= 50u) {
        last_tlm_ms = now_ms;
        LoraSnapshot snap;
        memset(&snap, 0, sizeof(snap));
        daucus_tlm_t &p = snap.pkt;
        p.seq        = tlm_seq++;
        p.t_ms       = (s_launch_ms != 0 && in_flight) ? (uint32_t)(now_ms - s_launch_ms) : now_ms;
        p.state      = (uint8_t)s_state;
        p.gps_sats   = s_gps.sats;
        p.flags      = s_flags;
        p.lat_1e7    = s_gps.lat_1e7;
        p.lon_1e7    = s_gps.lon_1e7;
        p.px_dm      = clamp_i16(s_kx.x[0] * 10.0f);
        p.py_dm      = clamp_i16(s_ky.x[0] * 10.0f);
        p.alt_cm     = clamp_i32(s_kz.x[0] * 100.0f);
        p.max_alt_cm = clamp_i32(s_apogee.max_alt_m * 100.0f);
        p.vx_cms     = clamp_i16(s_kx.x[1] * 100.0f);
        p.vy_cms     = clamp_i16(s_ky.x[1] * 100.0f);
        p.vz_cms     = clamp_i16(s_kz.x[1] * 100.0f);
        const float qs = (s_att.q[0] < 0.0f) ? -32767.0f : 32767.0f;
        p.qx         = clamp_i16(s_att.q[1] * qs);
        p.qy         = clamp_i16(s_att.q[2] * qs);
        p.qz         = clamp_i16(s_att.q[3] * qs);
        p.accel_mg   = clamp_i16(acc_g * 1000.0f);
        p.temp_c_x10 = clamp_i16(s_last_temp_c * 10.0f);
        p.pressure_pa = (uint32_t)(s_last_pressure > 0.0f ? lrintf(s_last_pressure) : 0L);

        uint16_t best_rms, best_f;
        exp_peak_channel(&best_rms, &best_f);
        if (s_exp_present) p.exp_flags = s_exp_st.flags;
        p.exp_rms_uv   = best_rms;
        p.exp_freq_x10 = best_f;
        p.gps_hdop_x10 = s_gps.hdop_x10;
        p.tvc_x_ddeg   = clamp_i16(s_tvc.cmd_x_deg * 10.0f);
        p.tvc_y_ddeg   = clamp_i16(s_tvc.cmd_y_deg * 10.0f);
        daucus_tlm_seal(&p);

        const float hz = in_flight ? PRM(LORA_FLIGHT_HZ) : PRM(LORA_GROUND_HZ);
        snap.period_ms = (hz > 0.2f) ? (uint32_t)lrintf(1000.0f / hz) : 500u;
        snap.freq_hz   = (uint32_t)lrintf(PRM(LORA_FREQ_MHZ) * 1e6f);
        snap.tx_dbm    = (uint8_t)lrintf(PRM(LORA_TX_DBM));
        tlm_publish(&snap);
    }

    // 7. LittleFS flight log at 50 Hz
    if (s_logging && (uint32_t)(now_ms - last_log_ms) >= (1000u / LOG_RATE_HZ)) {
        last_log_ms = now_ms;
        daucus_log_rec_t rec;
        memset(&rec, 0, sizeof(rec));
        rec.state          = (uint8_t)s_state;
        rec.flags          = s_flags;
        rec.t_ms           = now_ms;
        rec.px             = s_kx.x[0];
        rec.py             = s_ky.x[0];
        rec.pz             = s_kz.x[0];
        rec.vx             = s_kx.x[1];
        rec.vy             = s_ky.x[1];
        rec.vz             = s_kz.x[1];
        rec.ax             = s_att.a_pad[0];
        rec.ay             = s_att.a_pad[1];
        rec.az             = s_att.a_pad[2];
        const float qs     = (s_att.q[0] < 0.0f) ? -32767.0f : 32767.0f;
        rec.qx             = clamp_i16(s_att.q[1] * qs);
        rec.qy             = clamp_i16(s_att.q[2] * qs);
        rec.qz             = clamp_i16(s_att.q[3] * qs);
        rec.temp_c_x10     = clamp_i16(s_last_temp_c * 10.0f);
        rec.lat_1e7        = s_gps.lat_1e7;
        rec.lon_1e7        = s_gps.lon_1e7;
        rec.pressure_pa    = (uint32_t)(s_last_pressure > 0.0f ? lrintf(s_last_pressure) : 0L);
        exp_peak_channel(&rec.exp_rms_uv, &rec.exp_freq_x10);
        rec.gps_sats       = s_gps.sats;
        rec.servo_deployed = s_chute_deployed ? 1u : 0u;
        rec.tvc_x_ddeg     = clamp_i16(s_tvc.cmd_x_deg * 10.0f);
        rec.tvc_y_ddeg     = clamp_i16(s_tvc.cmd_y_deg * 10.0f);
        daucus_log_seal(&rec);
        log_append(&rec);
    }
    log_service(now_ms, s_tvc.active != 0);

    // 8. UI & USB Diagnostics
    rgb_service(now_ms);
    buzz_service(now_ms);
    usb_poll_rx();
    usb_service_dump();
    usb_emit_telemetry(now_ms, acc_g);
    s_usb.service();
}

// =====================================================================
//  11. CORE 1 — LK76 GPS (UART0 / Serial1) + LoRa Ra-02 (SPI1)
// =====================================================================
static DaucusNmea s_nmea;

static void gps_send_pcas(const char *body)
{
    uint8_t cs = 0;
    for (const char *p = body; *p; p++) cs ^= (uint8_t)*p;
    Serial1.printf("$%s*%02X\r\n", body, cs);
}

static bool gps_wait_nmea(uint32_t ms)
{
    const uint32_t end = millis() + ms;
    while ((int32_t)(millis() - end) < 0) {
        if (Serial1.available() && Serial1.read() == '$') return true;
        delay(2);
    }
    return false;
}

static void gps_open(uint32_t baud)
{
    Serial1.end();
    Serial1.setTX(DAUCUS_PIN_GPS_TX);
    Serial1.setRX(DAUCUS_PIN_GPS_RX);
    Serial1.setFIFOSize(256);
    Serial1.begin(baud);
    while (Serial1.available()) Serial1.read();
}

static void gps_configure_lk76(void)
{
    gps_open(GPS_BAUD_FAST);
    if (!gps_wait_nmea(1200)) {
        gps_open(GPS_BAUD_DEFAULT);
        if (!gps_wait_nmea(1200)) return; // silent GPS; keep listening at 9600
        gps_send_pcas("PCAS01,5");        // switch to 115200 baud
        delay(200);
        gps_open(GPS_BAUD_FAST);
        if (!gps_wait_nmea(1200)) {
            gps_open(GPS_BAUD_DEFAULT);
            return;
        }
    }
    gps_send_pcas("PCAS02,200");          // 5 Hz update rate
    delay(80);
    gps_send_pcas("PCAS03,1,0,0,0,1,0,0,0,0,0,,,0,0,,,,0"); // GGA + RMC only
}

static bool lora_configure(uint32_t freq_hz, uint8_t tx_dbm)
{
    if (!LoRa.begin((long)freq_hz)) return false;
    LoRa.setSpreadingFactor(DAUCUS_LORA_SF);
    LoRa.setSignalBandwidth((long)DAUCUS_LORA_BW_HZ);
    LoRa.setCodingRate4(DAUCUS_LORA_CR4);
    LoRa.setPreambleLength(DAUCUS_LORA_PREAMBLE);
    LoRa.setTxPower(tx_dbm > 20 ? 20 : tx_dbm);
    LoRa.enableCrc();
    return true;
}

// Core 1 only: radio settings in use, retry timer
static uint32_t s_radio_freq  = 0;
static uint8_t  s_radio_dbm   = 0;
static uint32_t s_radio_t_ms  = 0;

static void radio_start(uint32_t freq_hz, uint8_t tx_dbm)
{
    s_radio_freq = freq_hz;
    s_radio_dbm  = tx_dbm;
    s_radio_t_ms = millis();
    s_lora_ok    = lora_configure(freq_hz, tx_dbm);
}

void setup1()
{
    while (!s_core0_ready) tight_loop_contents();

    // 1. Configure LK76 GPS on Serial1 (GPIO0/1)
    s_nmea.begin();
    gps_configure_lk76();

    // 2. Configure LoRa Ra-02 on SPI1 (GPIO10/11/12/20/21/6)
    SPI1.setSCK(DAUCUS_PIN_LORA_SCK);
    SPI1.setRX(DAUCUS_PIN_LORA_MISO);
    SPI1.setTX(DAUCUS_PIN_LORA_MOSI);
    SPI1.begin();
    LoRa.setSPI(SPI1);
    LoRa.setPins(DAUCUS_PIN_LORA_CS, DAUCUS_PIN_LORA_RST, DAUCUS_PIN_LORA_DIO0);

    const uint32_t freq_hz = (uint32_t)lrintf(PRM(LORA_FREQ_MHZ) * 1e6f);
    const uint8_t  tx_dbm  = (uint8_t)lrintf(PRM(LORA_TX_DBM));
    radio_start(freq_hz, tx_dbm);
}

void loop1()
{
    static uint32_t last_tx_ms = 0;

    // 1. Drain LK76 NMEA stream
    for (int i = 0; i < 64 && Serial1.available(); i++) {
        if (s_nmea.feed((char)Serial1.read(), millis()))
            gps_publish(&s_nmea.fix());
    }

    // 2. Transmit LoRa telemetry at requested flight/ground cadence
    LoraSnapshot snap;
    if (!tlm_acquire(&snap) || snap.period_ms == 0) return;
    const uint32_t now = millis();

    if (snap.freq_hz != s_radio_freq || snap.tx_dbm != s_radio_dbm) {
        radio_start(snap.freq_hz, snap.tx_dbm);
        return;
    }
    if (!s_lora_ok) {
        // Radio missing or lost (brown-out, vibration): try again every 3 s
        if ((uint32_t)(now - s_radio_t_ms) >= 3000u) radio_start(snap.freq_hz, snap.tx_dbm);
        return;
    }
    if ((uint32_t)(now - last_tx_ms) < snap.period_ms) return;

    // One packet is ~59 ms on air (64 B, SF7, 250 kHz). It is sent asynchronously
    // so GPS keeps flowing and a dead radio cannot hang this core.
    if (!LoRa.beginPacket()) {
        if ((uint32_t)(now - last_tx_ms) >= snap.period_ms + 500u) {
            s_radio_t_ms = now;
            s_lora_ok    = false;        // still "transmitting": restart it
        }
        return;
    }
    last_tx_ms = now;
    LoRa.write((const uint8_t *)&snap.pkt, sizeof(snap.pkt));
    LoRa.endPacket(true);
    s_lora_tx_count = s_lora_tx_count + 1u;
}
