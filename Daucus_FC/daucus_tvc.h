// =====================================================================
//  Daucus Flight Computer — 2-Axis TVC Attitude PID Controller
//
//  Pure C/C++ with zero Arduino dependency so it can be unit-tested on
//  a workstation and kept bit-consistent with Diagnostics/tvc_sim.py.
//
//  Control law (per gimbal axis, evaluated at 200 Hz):
//      u = Kp * err_deg + I_term - Kd * rate_dps
//  where:
//      err_deg  : body-frame attitude error [deg], computed directly from
//                 the body->pad rotation matrix R (no Euler gimbal lock)
//      rate_dps : body angular rate [deg/s] from the IMU gyro (derivative
//                 on measurement -> zero derivative kick)
//      I_term   : conditionally integrated with anti-windup clamp
//
//  Units:
//      Kp  [deg_nozzle / deg_tilt]   (dimensionless)
//      Ki  [deg_nozzle / (deg_tilt * s)]
//      Kd  [deg_nozzle / (deg/s)]    ([s])
// =====================================================================
#ifndef DAUCUS_TVC_H
#define DAUCUS_TVC_H

#include <stdint.h>
#include <math.h>

#ifndef DAUCUS_RAD_TO_DEG
#  define DAUCUS_RAD_TO_DEG 57.29577951308232f
#endif
#ifndef DAUCUS_DEG_TO_RAD
#  define DAUCUS_DEG_TO_RAD 0.017453292519943295f
#endif

typedef struct {
    float kp;            // proportional gain [deg / deg]
    float ki;            // integral gain [deg / (deg * s)]
    float kd;            // derivative gain [deg / (deg/s)]
    float max_deg;       // symmetric nozzle deflection limit [deg]
    float i_max_deg;     // integrator contribution clamp [deg]
    float min_g;         // minimum specific force [g] to keep TVC active (motor burn)
    float target_x_deg;  // commanded tilt toward pad East  (+X) [deg]
    float target_y_deg;  // commanded tilt toward pad North (+Y) [deg]
    uint8_t mount_mode;  // 0: -Y nose (default), 1: +Z nose, 2: +Y nose, 3: +X nose
} daucus_tvc_cfg_t;

typedef struct {
    float    integ_x;    // integrator state X [deg]
    float    integ_y;    // integrator state Y [deg]
    float    err_x_deg;  // last body-axis X error [deg]
    float    err_y_deg;  // last body-axis Y error [deg]
    float    cmd_x_deg;  // commanded nozzle angle X [deg]
    float    cmd_y_deg;  // commanded nozzle angle Y [deg]
    uint32_t low_g_ms;   // timestamp when accel first fell below min_g (burnout debounce)
    uint8_t  active;     // 1 when TVC is actively steering
} daucus_tvc_t;

static inline void daucus_tvc_reset(daucus_tvc_t *t)
{
    t->integ_x   = 0.0f;
    t->integ_y   = 0.0f;
    t->err_x_deg = 0.0f;
    t->err_y_deg = 0.0f;
    t->cmd_x_deg = 0.0f;
    t->cmd_y_deg = 0.0f;
    t->low_g_ms  = 0;
    t->active    = 0;
}

static inline float daucus_tvc_clamp(float v, float lo, float hi)
{
    if (v < lo) return lo;
    if (v > hi) return hi;
    return v;
}

/**
 * Compute body-frame attitude error (ex_deg, ey_deg) and corresponding body
 * angular rates (wx_dps, wy_dps) for the two lateral axes perpendicular to
 * the rocket nose axis, using rotation matrix R (body -> pad-ENU).
 *
 * Positive error about a lateral body axis means rotating positively around
 * that axis moves the rocket nose toward the target direction.
 */
static inline void daucus_tvc_attitude_error(
    const float R[3][3],
    const float w_body_dps[3],
    uint8_t mount_mode,
    float target_e_deg,
    float target_n_deg,
    float *ex_deg,
    float *ey_deg,
    float *wx_dps,
    float *wy_dps)
{
    // Target direction in pad-ENU (default straight up (0, 0, 1))
    const float te = target_e_deg * DAUCUS_DEG_TO_RAD;
    const float tn = target_n_deg * DAUCUS_DEG_TO_RAD;
    float zp[3] = { sinf(te), sinf(tn), 1.0f };
    const float zn = sqrtf(zp[0]*zp[0] + zp[1]*zp[1] + zp[2]*zp[2]);
    if (zn > 1e-6f) { zp[0] /= zn; zp[1] /= zn; zp[2] /= zn; }

    // Rotate target into body frame: zb = R^T * zp
    const float zb[3] = {
        R[0][0]*zp[0] + R[1][0]*zp[1] + R[2][0]*zp[2],
        R[0][1]*zp[0] + R[1][1]*zp[1] + R[2][1]*zp[2],
        R[0][2]*zp[0] + R[1][2]*zp[1] + R[2][2]*zp[2]
    };

    // Select nose unit vector and orthonormal right-handed lateral axes (ax0, ax1)
    // in TriSense board coordinates.
    float n[3], a0[3], a1[3];
    switch (mount_mode) {
    case 1: // +Z nose
        n[0]=0;  n[1]=0;  n[2]=1;
        a0[0]=1; a0[1]=0; a0[2]=0;
        a1[0]=0; a1[1]=1; a1[2]=0;
        break;
    case 2: // +Y nose
        n[0]=0;  n[1]=1;  n[2]=0;
        a0[0]=0; a0[1]=0; a0[2]=1;
        a1[0]=1; a1[1]=0; a1[2]=0;
        break;
    case 3: // +X nose
        n[0]=1;  n[1]=0;  n[2]=0;
        a0[0]=0; a0[1]=1; a0[2]=0;
        a1[0]=0; a1[1]=0; a1[2]=1;
        break;
    default: // 0: -Y nose (TriSense upright like Daidalos)
        n[0]=0;  n[1]=-1; n[2]=0;
        a0[0]=1; a0[1]=0; a0[2]=0;
        a1[0]=0; a1[1]=0; a1[2]=1;
        break;
    }

    // Cross product e = n x zb (rotation vector from nose to target in body frame)
    const float cx = n[1]*zb[2] - n[2]*zb[1];
    const float cy = n[2]*zb[0] - n[0]*zb[2];
    const float cz = n[0]*zb[1] - n[1]*zb[0];
    const float sin_th = sqrtf(cx*cx + cy*cy + cz*cz);
    const float cos_th = n[0]*zb[0] + n[1]*zb[1] + n[2]*zb[2];

    float scale = DAUCUS_RAD_TO_DEG;
    if (sin_th > 1e-5f) {
        const float theta = atan2f(sin_th, cos_th);
        scale = (theta / sin_th) * DAUCUS_RAD_TO_DEG;
    }

    // Project error vector and gyro rates onto the two TVC control axes
    *ex_deg = (cx*a0[0] + cy*a0[1] + cz*a0[2]) * scale;
    *ey_deg = (cx*a1[0] + cy*a1[1] + cz*a1[2]) * scale;
    *wx_dps = w_body_dps[0]*a0[0] + w_body_dps[1]*a0[1] + w_body_dps[2]*a0[2];
    *wy_dps = w_body_dps[0]*a1[0] + w_body_dps[1]*a1[1] + w_body_dps[2]*a1[2];
}

/** Single-axis PID step with derivative on gyro rate and conditional anti-windup. */
static inline float daucus_tvc_pid_axis(
    float err_deg,
    float rate_dps,
    float dt,
    const daucus_tvc_cfg_t *cfg,
    float *integ)
{
    const float p_term = cfg->kp * err_deg;
    const float d_term = -cfg->kd * rate_dps;
    const float unsat  = p_term + *integ + d_term;
    const float lim    = cfg->max_deg > 0.0f ? cfg->max_deg : 7.0f;

    // Conditional integration: only integrate if not pushing deeper into saturation
    if (cfg->ki > 0.0f && dt > 0.0f && dt < 0.1f) {
        const int sat_hi = (unsat >=  lim) && (err_deg > 0.0f);
        const int sat_lo = (unsat <= -lim) && (err_deg < 0.0f);
        if (!sat_hi && !sat_lo) {
            *integ += cfg->ki * err_deg * dt;
            const float ilim = cfg->i_max_deg >= 0.0f ? cfg->i_max_deg : lim * 0.5f;
            *integ = daucus_tvc_clamp(*integ, -ilim, ilim);
        }
    }

    return daucus_tvc_clamp(p_term + *integ + d_term, -lim, lim);
}

/**
 * Full 2-axis TVC update step.
 *
 * `allow_steer` should be true ONLY during powered ASCENT.
 * When `accel_g` drops below `cfg->min_g` for > 200 ms (motor burnout),
 * TVC smoothly centers the gimbal to 0 deg and freezes integration.
 */
static inline void daucus_tvc_step(
    daucus_tvc_t *t,
    const daucus_tvc_cfg_t *cfg,
    const float R[3][3],
    const float w_body_dps[3],
    float accel_g,
    int allow_steer,
    float dt,
    uint32_t now_ms)
{
    float ex = 0.0f, ey = 0.0f, wx = 0.0f, wy = 0.0f;
    daucus_tvc_attitude_error(R, w_body_dps, cfg->mount_mode,
                              cfg->target_x_deg, cfg->target_y_deg,
                              &ex, &ey, &wx, &wy);
    t->err_x_deg = ex;
    t->err_y_deg = ey;

    if (!allow_steer) {
        t->active    = 0;
        t->low_g_ms  = 0;
        t->integ_x   = 0.0f;
        t->integ_y   = 0.0f;
        t->cmd_x_deg = 0.0f;
        t->cmd_y_deg = 0.0f;
        return;
    }

    // Burn-phase gating with 200 ms burnout debounce
    if (accel_g >= cfg->min_g) {
        t->low_g_ms = 0;
        t->active   = 1;
    } else if (t->active) {
        const uint32_t stamp = now_ms ? now_ms : 1u;
        if (t->low_g_ms == 0) t->low_g_ms = stamp;
        if ((uint32_t)(stamp - t->low_g_ms) >= 200u) {
            t->active    = 0;
            t->integ_x   = 0.0f;
            t->integ_y   = 0.0f;
            t->cmd_x_deg = 0.0f;
            t->cmd_y_deg = 0.0f;
            return;
        }
    } else {
        t->cmd_x_deg = 0.0f;
        t->cmd_y_deg = 0.0f;
        return;
    }

    t->cmd_x_deg = daucus_tvc_pid_axis(ex, wx, dt, cfg, &t->integ_x);
    t->cmd_y_deg = daucus_tvc_pid_axis(ey, wy, dt, cfg, &t->integ_y);
}

/** Convert nozzle angle [deg] to clamped servo PWM pulse [us]. */
static inline uint16_t daucus_tvc_deg_to_us(float deg, float trim_us, float us_per_deg, float sign)
{
    const float s  = (sign < 0.0f) ? -1.0f : 1.0f;
    float us = trim_us + s * deg * us_per_deg;
    if (us < 500.0f)  us = 500.0f;
    if (us > 2500.0f) us = 2500.0f;
    return (uint16_t)lrintf(us);
}

#endif // DAUCUS_TVC_H
