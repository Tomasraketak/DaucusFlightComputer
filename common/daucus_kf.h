// =====================================================================
//  Daucus Flight Computer — 1-axis 3-state Kalman Filter & Apogee Detector
//
//  Pure C/C++ arithmetic with zero Arduino dependency so it can be unit-
//  tested on a host workstation (see test/test_daucus.cpp).
//
//  Filter state per ENU axis (East, North, Up):
//      x = [ position (m), velocity (m/s), accel_bias (m/s^2) ]
//  Continuous model:
//      p' = v
//      v' = (u - b) + w_a
//      b' = w_b
// =====================================================================
#ifndef DAUCUS_KF_H
#define DAUCUS_KF_H

#include <stdint.h>
#include <math.h>

typedef struct {
    float x[3];       // [pos, vel, acc_bias]
    float P[3][3];    // covariance
} daucus_kf_t;

// Process noise used when the IMU is lost and the motion is unknown to the
// filter: large enough that vz follows the barometer through burnout & apogee.
#define DAUCUS_KF_NO_IMU_PSD   12.0f

static inline void daucus_kf_reset(daucus_kf_t *k, float p0, float v0,
                                   float sig_p, float sig_v, float sig_b)
{
    k->x[0] = p0;
    k->x[1] = v0;
    k->x[2] = 0.0f;
    for (uint8_t i = 0; i < 3; i++)
        for (uint8_t j = 0; j < 3; j++)
            k->P[i][j] = 0.0f;
    k->P[0][0] = sig_p * sig_p;
    k->P[1][1] = sig_v * sig_v;
    k->P[2][2] = sig_b * sig_b;
}

static inline void daucus_kf_predict(daucus_kf_t *k, float u, float dt,
                                     float acc_psd, float bias_rw)
{
    if (!(dt > 0.0f && dt < 0.5f)) return;
    const float h = 0.5f * dt * dt;
    const float a = u - k->x[2];

    k->x[0] += k->x[1] * dt + a * h;
    k->x[1] += a * dt;

    // A = F * P
    float A[3][3];
    for (uint8_t j = 0; j < 3; j++) {
        A[0][j] = k->P[0][j] + dt * k->P[1][j] - h * k->P[2][j];
        A[1][j] = k->P[1][j] - dt * k->P[2][j];
        A[2][j] = k->P[2][j];
    }

    // P = A * F^T
    for (uint8_t i = 0; i < 3; i++) {
        const float a0 = A[i][0], a1 = A[i][1], a2 = A[i][2];
        k->P[i][0] = a0 + dt * a1 - h * a2;
        k->P[i][1] = a1 - dt * a2;
        k->P[i][2] = a2;
    }

    const float qa  = acc_psd * acc_psd;
    const float qb  = bias_rw * bias_rw;
    const float dt2 = dt * dt;
    k->P[0][0] += qa * dt2 * dt * (1.0f / 3.0f);
    k->P[0][1] += qa * dt2 * 0.5f;
    k->P[1][0] += qa * dt2 * 0.5f;
    k->P[1][1] += qa * dt;
    k->P[2][2] += qb * dt;
}

/**
 * Scalar measurement update for state index idx (0=pos, 1=vel).
 * Returns 1 if accepted, 0 if rejected by innovation gate (gate_sigma <= 0 disables gate).
 */
static inline int daucus_kf_correct(daucus_kf_t *k, uint8_t idx, float z,
                                    float R, float gate_sigma)
{
    if (idx > 2 || !(R > 0.0f)) return 0;
    const float S = k->P[idx][idx] + R;
    if (!(S > 0.0f)) return 0;
    const float y = z - k->x[idx];

    if (gate_sigma > 0.0f && (y * y) > (gate_sigma * gate_sigma * S))
        return 0;

    const float invS = 1.0f / S;
    const float K0 = k->P[0][idx] * invS;
    const float K1 = k->P[1][idx] * invS;
    const float K2 = k->P[2][idx] * invS;

    k->x[0] += K0 * y;
    k->x[1] += K1 * y;
    k->x[2] += K2 * y;

    const float r0 = k->P[idx][0], r1 = k->P[idx][1], r2 = k->P[idx][2];
    k->P[0][0] -= K0 * r0; k->P[0][1] -= K0 * r1; k->P[0][2] -= K0 * r2;
    k->P[1][0] -= K1 * r0; k->P[1][1] -= K1 * r1; k->P[1][2] -= K1 * r2;
    k->P[2][0] -= K2 * r0; k->P[2][1] -= K2 * r1; k->P[2][2] -= K2 * r2;

    // Re-symmetrise P to avoid single-precision drift
    k->P[0][1] = k->P[1][0] = 0.5f * (k->P[0][1] + k->P[1][0]);
    k->P[0][2] = k->P[2][0] = 0.5f * (k->P[0][2] + k->P[2][0]);
    k->P[1][2] = k->P[2][1] = 0.5f * (k->P[1][2] + k->P[2][1]);
    return 1;
}

static inline float daucus_kf_sigma(const daucus_kf_t *k, uint8_t idx)
{
    return (idx < 3 && k->P[idx][idx] > 0.0f) ? sqrtf(k->P[idx][idx]) : 0.0f;
}

static inline void daucus_kf_clamp_bias(daucus_kf_t *k, float limit)
{
    if (k->x[2] >  limit) k->x[2] =  limit;
    if (k->x[2] < -limit) k->x[2] = -limit;
}

// =====================================================================
//  Apogee Detector
//
//  Combines Kalman vertical velocity, barometric altitude drop from peak,
//  motor-burnout lockout, and optional safety backup timeout.
// =====================================================================
typedef enum {
    DAUCUS_APOGEE_NONE    = 0,
    DAUCUS_APOGEE_PRIMARY = 1,  // vz <= thresh AND alt drop >= drop_m held
    DAUCUS_APOGEE_VEL     = 2,  // sustained negative velocity vz < -2.5 m/s
    DAUCUS_APOGEE_TIMEOUT = 3   // backup flight timer expired
} daucus_apogee_reason_t;

typedef struct {
    float    min_time_s;      // min flight time before apogee allowed (e.g. 1.5 s)
    float    min_alt_m;       // min peak altitude before apogee allowed (e.g. 10 m)
    float    drop_m;          // altitude drop from max_alt to confirm apogee (e.g. 1.5 m)
    float    vz_thresh_mps;   // vertical velocity threshold (e.g. 0.5 m/s)
    uint32_t hold_ms;         // continuous hold time for primary trigger (e.g. 150 ms)
    float    backup_s;        // backup timeout in seconds (0 = disabled)
} daucus_apogee_cfg_t;

typedef struct {
    float    max_alt_m;
    uint32_t primary_since_ms;
    uint32_t vel_since_ms;
    uint8_t  triggered;
    uint8_t  reason;
} daucus_apogee_t;

static inline void daucus_apogee_reset(daucus_apogee_t *a)
{
    a->max_alt_m        = 0.0f;
    a->primary_since_ms = 0;
    a->vel_since_ms     = 0;
    a->triggered        = 0;
    a->reason           = DAUCUS_APOGEE_NONE;
}

static inline daucus_apogee_reason_t daucus_apogee_step(
    daucus_apogee_t *a,
    const daucus_apogee_cfg_t *cfg,
    float alt_m,
    float vz_mps,
    float accel_g,
    float t_flight_s,
    uint32_t now_ms)
{
    if (a->triggered) return (daucus_apogee_reason_t)a->reason;

    if (alt_m > a->max_alt_m) a->max_alt_m = alt_m;

    // Backup timer fires even if sensors degraded (still waits at least min_time_s)
    if (cfg->backup_s > 0.0f && t_flight_s >= cfg->backup_s && t_flight_s >= cfg->min_time_s) {
        a->triggered = 1;
        a->reason    = DAUCUS_APOGEE_TIMEOUT;
        return DAUCUS_APOGEE_TIMEOUT;
    }

    // Lockout while motor is burning (high axial acceleration) or too early/low
    if (t_flight_s < cfg->min_time_s || a->max_alt_m < cfg->min_alt_m || accel_g > 2.5f) {
        a->primary_since_ms = 0;
        a->vel_since_ms     = 0;
        return DAUCUS_APOGEE_NONE;
    }

    const uint32_t stamp = now_ms ? now_ms : 1u;

    // Primary: velocity near/below zero AND altitude dropped below peak
    if (vz_mps <= cfg->vz_thresh_mps && alt_m <= (a->max_alt_m - cfg->drop_m)) {
        if (a->primary_since_ms == 0) a->primary_since_ms = stamp;
        if ((uint32_t)(stamp - a->primary_since_ms) >= cfg->hold_ms) {
            a->triggered = 1;
            a->reason    = DAUCUS_APOGEE_PRIMARY;
            return DAUCUS_APOGEE_PRIMARY;
        }
    } else {
        a->primary_since_ms = 0;
    }

    // Secondary: clearly descending by velocity even if baro peak had a spike
    if (vz_mps <= -4.0f) {
        if (a->vel_since_ms == 0) a->vel_since_ms = stamp;
        const uint32_t vel_hold = cfg->hold_ms > 400u ? cfg->hold_ms : 400u;
        if ((uint32_t)(stamp - a->vel_since_ms) >= vel_hold) {
            a->triggered = 1;
            a->reason    = DAUCUS_APOGEE_VEL;
            return DAUCUS_APOGEE_VEL;
        }
    } else {
        a->vel_since_ms = 0;
    }

    return DAUCUS_APOGEE_NONE;
}

#endif // DAUCUS_KF_H
