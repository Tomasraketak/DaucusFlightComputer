// =====================================================================
//  Daucus Flight Computer — Persistent Parameter Table
//
//  Saved to LittleFS (/params.bin) on the XIAO RP2350 internal flash,
//  edited live from the PyQt6 diagnostic console over USB.
// =====================================================================
#ifndef DAUCUS_PARAMS_H
#define DAUCUS_PARAMS_H

#include <stdint.h>
#include <stddef.h>
#include <string.h>
#include <math.h>
#include "daucus_protocol.h"

#define DAUCUS_PARAMS_MAGIC     0x44415550UL  // "DAUP"
#define DAUCUS_PARAMS_LAYOUT    2u

typedef enum {
    // Flight & Apogee
    DAUCUS_P_LAUNCH_G = 0,
    DAUCUS_P_LAUNCH_ALT_M,
    DAUCUS_P_APOGEE_MIN_S,
    DAUCUS_P_APOGEE_MIN_ALT,
    DAUCUS_P_APOGEE_DROP_M,
    DAUCUS_P_APOGEE_VZ_MPS,
    DAUCUS_P_APOGEE_HOLD_MS,
    DAUCUS_P_APOGEE_BACKUP_S,
    DAUCUS_P_LANDED_HOLD_S,
    DAUCUS_P_TRH_MODE,

    // Parachute Servo
    DAUCUS_P_SRV_PIN,
    DAUCUS_P_SRV_LOCK_US,
    DAUCUS_P_SRV_DEPLOY_US,
    DAUCUS_P_SRV_AUX_LOCK_US,
    DAUCUS_P_SRV_AUX_DEP_US,
    DAUCUS_P_SRV_HOLD_S,

    // TVC Rocket Mode (GPIO9 = TVC X, GPIO7 = TVC Y; parachute moves to srv.pin e.g. GPIO28/27 or 0)
    DAUCUS_P_TVC_ENABLE,
    DAUCUS_P_TVC_KP,
    DAUCUS_P_TVC_KI,
    DAUCUS_P_TVC_KD,
    DAUCUS_P_TVC_MAX_DEG,
    DAUCUS_P_TVC_I_MAX_DEG,
    DAUCUS_P_TVC_MIN_G,
    DAUCUS_P_TVC_X_TRIM_US,
    DAUCUS_P_TVC_Y_TRIM_US,
    DAUCUS_P_TVC_US_PER_DEG,
    DAUCUS_P_TVC_X_SIGN,
    DAUCUS_P_TVC_Y_SIGN,
    DAUCUS_P_TVC_TARGET_X,
    DAUCUS_P_TVC_TARGET_Y,

    // Navigation & GPS
    DAUCUS_P_GPS_LATENCY_MS,
    DAUCUS_P_PAD_LAT_DEG,
    DAUCUS_P_PAD_LON_DEG,
    DAUCUS_P_MAG_DECL_DEG,
    DAUCUS_P_MOUNT_MODE,

    // IMU Calibration (board axes)
    DAUCUS_P_IMU_ACC_OFF_X,
    DAUCUS_P_IMU_ACC_OFF_Y,
    DAUCUS_P_IMU_ACC_OFF_Z,
    DAUCUS_P_IMU_ACC_SCL_X,
    DAUCUS_P_IMU_ACC_SCL_Y,
    DAUCUS_P_IMU_ACC_SCL_Z,
    DAUCUS_P_IMU_GYR_OFF_X,
    DAUCUS_P_IMU_GYR_OFF_Y,
    DAUCUS_P_IMU_GYR_OFF_Z,
    DAUCUS_P_IMU_MAG_HI_X,
    DAUCUS_P_IMU_MAG_HI_Y,
    DAUCUS_P_IMU_MAG_HI_Z,
    DAUCUS_P_IMU_MAG_SI_00,
    DAUCUS_P_IMU_MAG_SI_01,
    DAUCUS_P_IMU_MAG_SI_02,
    DAUCUS_P_IMU_MAG_SI_10,
    DAUCUS_P_IMU_MAG_SI_11,
    DAUCUS_P_IMU_MAG_SI_12,
    DAUCUS_P_IMU_MAG_SI_20,
    DAUCUS_P_IMU_MAG_SI_21,
    DAUCUS_P_IMU_MAG_SI_22,

    // LoRa Telemetry
    DAUCUS_P_LORA_FREQ_MHZ,
    DAUCUS_P_LORA_TX_DBM,
    DAUCUS_P_LORA_FLIGHT_HZ,
    DAUCUS_P_LORA_GROUND_HZ,

    // Experiment Board (I2C 0x42)
    DAUCUS_P_EXP_AUTO_REC,
    DAUCUS_P_EXP_GAIN_CODE,
    DAUCUS_P_EXP_RATE_CODE,

    DAUCUS_PARAM_COUNT
} daucus_param_id_t;

typedef struct {
    const char *key;
    float       def_val;
    float       min_val;
    float       max_val;
} daucus_param_meta_t;

static const daucus_param_meta_t DAUCUS_PARAM_META[DAUCUS_PARAM_COUNT] = {
    // Flight & Apogee
    { "flt.launch_g",        3.0f,     1.5f,     15.0f   },
    { "flt.launch_alt_m",    8.0f,     2.0f,     50.0f   },
    { "flt.apogee_min_s",    1.5f,     0.3f,     10.0f   },
    { "flt.apogee_min_alt",  10.0f,    1.0f,     200.0f  },
    { "flt.apogee_drop_m",   1.5f,     0.3f,     20.0f   },
    { "flt.apogee_vz_mps",   0.5f,    -5.0f,     5.0f    },
    { "flt.apogee_hold_ms",  150.0f,   40.0f,    1000.0f },
    { "flt.apogee_backup_s", 20.0f,    0.0f,     120.0f  },
    { "flt.landed_hold_s",   5.0f,     1.0f,     30.0f   },
    { "flt.trh_mode",        1.0f,     0.0f,     2.0f    }, // 0=off, 1=liftoff breakwire, 2=RBF arm

    // Parachute Servo (SR1_5V1: GPIO9=CH1, GPIO7=CH2, GPIO28=CH3, GPIO27=CH4, 0=none)
    { "srv.pin",             9.0f,     0.0f,     28.0f   },
    { "srv.lock_us",         1000.0f,  500.0f,   2500.0f },
    { "srv.deploy_us",       2000.0f,  500.0f,   2500.0f },
    { "srv.aux_lock_us",     1000.0f,  500.0f,   2500.0f },
    { "srv.aux_deploy_us",   2000.0f,  500.0f,   2500.0f },
    { "srv.hold_s",          4.0f,     0.0f,     60.0f   }, // 0 = hold forever

    // TVC Rocket Mode
    { "tvc.enable",          0.0f,     0.0f,     1.0f    }, // 0=classic rocket, 1=TVC rocket
    { "tvc.kp",              0.60f,    0.0f,     10.0f   },
    { "tvc.ki",              0.15f,    0.0f,     10.0f   },
    { "tvc.kd",              0.12f,    0.0f,     5.0f    },
    { "tvc.max_deg",         7.0f,     1.0f,     20.0f   },
    { "tvc.i_max_deg",       3.0f,     0.0f,     15.0f   },
    { "tvc.min_g",           1.5f,     0.5f,     5.0f    },
    { "tvc.x_trim_us",       1500.0f,  800.0f,   2200.0f },
    { "tvc.y_trim_us",       1500.0f,  800.0f,   2200.0f },
    { "tvc.us_per_deg",      25.0f,    2.0f,     120.0f  },
    { "tvc.x_sign",          1.0f,    -1.0f,     1.0f    },
    { "tvc.y_sign",          1.0f,    -1.0f,     1.0f    },
    { "tvc.target_x_deg",    0.0f,    -25.0f,    25.0f   },
    { "tvc.target_y_deg",    0.0f,    -25.0f,    25.0f   },

    // Navigation & GPS
    { "nav.gps_latency_ms",  60.0f,    0.0f,     500.0f  },
    { "nav.pad_lat_deg",     0.0f,    -90.0f,    90.0f   },
    { "nav.pad_lon_deg",     0.0f,    -180.0f,   180.0f  },
    { "nav.mag_decl_deg",    5.6f,    -30.0f,    30.0f   },
    { "nav.mount_mode",      0.0f,     0.0f,     3.0f    }, // 0=-Y up, 1=+Z up, 2=+Y up, 3=+X up

    // IMU Calibration
    { "imu.acc_off_x",       0.0f,    -0.5f,     0.5f    },
    { "imu.acc_off_y",       0.0f,    -0.5f,     0.5f    },
    { "imu.acc_off_z",       0.0f,    -0.5f,     0.5f    },
    { "imu.acc_scale_x",     1.0f,     0.8f,     1.2f    },
    { "imu.acc_scale_y",     1.0f,     0.8f,     1.2f    },
    { "imu.acc_scale_z",     1.0f,     0.8f,     1.2f    },
    { "imu.gyr_off_x",       0.0f,    -10.0f,    10.0f   },
    { "imu.gyr_off_y",       0.0f,    -10.0f,    10.0f   },
    { "imu.gyr_off_z",       0.0f,    -10.0f,    10.0f   },
    { "imu.mag_hi_x",        0.0f,    -200.0f,   200.0f  },
    { "imu.mag_hi_y",        0.0f,    -200.0f,   200.0f  },
    { "imu.mag_hi_z",        0.0f,    -200.0f,   200.0f  },
    { "imu.mag_si_00",       1.0f,     0.5f,     1.5f    },
    { "imu.mag_si_01",       0.0f,    -0.5f,     0.5f    },
    { "imu.mag_si_02",       0.0f,    -0.5f,     0.5f    },
    { "imu.mag_si_10",       0.0f,    -0.5f,     0.5f    },
    { "imu.mag_si_11",       1.0f,     0.5f,     1.5f    },
    { "imu.mag_si_12",       0.0f,    -0.5f,     0.5f    },
    { "imu.mag_si_20",       0.0f,    -0.5f,     0.5f    },
    { "imu.mag_si_21",       0.0f,    -0.5f,     0.5f    },
    { "imu.mag_si_22",       1.0f,     0.5f,     1.5f    },

    // LoRa
    { "lora.freq_mhz",       433.0f,   430.0f,   440.0f  },
    { "lora.tx_dbm",         17.0f,    2.0f,     20.0f   },
    { "lora.flight_hz",      5.0f,     1.0f,     10.0f   },
    { "lora.ground_hz",      2.0f,     0.5f,     5.0f    },

    // Experiment board
    { "exp.auto_rec",        1.0f,     0.0f,     1.0f    },
    { "exp.gain_code",       5.0f,     0.0f,     7.0f    }, // 5 = gain 32x
    { "exp.rate_code",       6.0f,     0.0f,     6.0f    }  // 6 = 2000 SPS turbo
};

#pragma pack(push, 1)
typedef struct {
    uint32_t magic;
    uint16_t layout;
    uint16_t count;
    float    v[DAUCUS_PARAM_COUNT];
    uint16_t crc16;
} daucus_params_t;
#pragma pack(pop)

static inline void daucus_params_defaults(daucus_params_t *p)
{
    memset(p, 0, sizeof(*p));
    p->magic  = DAUCUS_PARAMS_MAGIC;
    p->layout = DAUCUS_PARAMS_LAYOUT;
    p->count  = DAUCUS_PARAM_COUNT;
    for (uint16_t i = 0; i < DAUCUS_PARAM_COUNT; i++)
        p->v[i] = DAUCUS_PARAM_META[i].def_val;
    p->crc16 = daucus_crc16(p, sizeof(*p) - 2u);
}

static inline int daucus_params_valid(const daucus_params_t *p)
{
    if (p->magic != DAUCUS_PARAMS_MAGIC) return 0;
    if (p->layout != DAUCUS_PARAMS_LAYOUT) return 0;
    if (p->count != DAUCUS_PARAM_COUNT) return 0;
    if (daucus_crc16(p, sizeof(*p) - 2u) != p->crc16) return 0;
    for (uint16_t i = 0; i < DAUCUS_PARAM_COUNT; i++) {
        if (!isfinite(p->v[i])) return 0;
    }
    return 1;
}

static inline void daucus_params_seal(daucus_params_t *p)
{
    p->magic  = DAUCUS_PARAMS_MAGIC;
    p->layout = DAUCUS_PARAMS_LAYOUT;
    p->count  = DAUCUS_PARAM_COUNT;
    p->crc16  = daucus_crc16(p, sizeof(*p) - 2u);
}

static inline int daucus_param_find(const char *key)
{
    for (int i = 0; i < DAUCUS_PARAM_COUNT; i++)
        if (strcmp(DAUCUS_PARAM_META[i].key, key) == 0) return i;
    return -1;
}

static inline int daucus_param_set(daucus_params_t *p, int id, float val)
{
    if (id < 0 || id >= DAUCUS_PARAM_COUNT || !isfinite(val)) return 0;
    const daucus_param_meta_t *m = &DAUCUS_PARAM_META[id];
    if (val < m->min_val) val = m->min_val;
    if (val > m->max_val) val = m->max_val;
    p->v[id] = val;
    daucus_params_seal(p);
    return 1;
}

#endif // DAUCUS_PARAMS_H
