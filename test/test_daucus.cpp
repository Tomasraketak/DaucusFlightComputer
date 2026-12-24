#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <cmath>

#include "../common/daucus_kf.h"
#include "../common/daucus_protocol.h"
#include "../common/daucus_params.h"
#include "../common/daucus_tvc.h"
#include "../common/daucus_nmea.h"

static int s_fails = 0;

#define CHECK(cond, msg) do { \
    if (!(cond)) { \
        std::fprintf(stderr, "FAIL [%s:%d]: %s\n", __FILE__, __LINE__, (msg)); \
        s_fails++; \
    } \
} while (0)

static void test_kf_predict_and_correct(void)
{
    daucus_kf_t k;
    daucus_kf_reset(&k, 0.0f, 0.0f, 1.0f, 0.5f, 0.2f);

    // 1 second of constant 10 m/s^2 acceleration at 200 Hz -> p=5 m, v=10 m/s
    for (int i = 0; i < 200; i++) {
        daucus_kf_predict(&k, 10.0f, 0.005f, 0.3f, 0.01f);
    }
    CHECK(std::fabs(k.x[0] - 5.0f) < 0.05f, "KF position integration");
    CHECK(std::fabs(k.x[1] - 10.0f) < 0.05f, "KF velocity integration");
    CHECK(std::fabs(k.P[0][1] - k.P[1][0]) < 1e-6f, "KF P[0][1] symmetry");
    CHECK(std::fabs(k.P[0][2] - k.P[2][0]) < 1e-6f, "KF P[0][2] symmetry");

    // Reject wild 500 m outlier via 4-sigma innovation gate
    int ok = daucus_kf_correct(&k, 0, 500.0f, 0.25f, 4.0f);
    CHECK(ok == 0, "KF innovation gate should reject 500 m outlier");

    // Accept realistic measurement near 5.1 m
    ok = daucus_kf_correct(&k, 0, 5.1f, 0.25f, 4.0f);
    CHECK(ok == 1, "KF should accept realistic barometer update");
    CHECK(k.x[0] > 5.0f && k.x[0] < 5.15f, "KF update should pull toward 5.1 m");
}

static void test_apogee_detector_nominal_flight(void)
{
    daucus_apogee_t ap;
    daucus_apogee_reset(&ap);

    daucus_apogee_cfg_t cfg = {};
    cfg.min_time_s    = 1.5f;
    cfg.min_alt_m     = 10.0f;
    cfg.drop_m        = 1.5f;
    cfg.vz_thresh_mps = 0.5f;
    cfg.hold_ms       = 150;
    cfg.backup_s      = 25.0f;

    // Simulate 1-D rocket: 2 s burn at +40 m/s^2 (5g), then ballistic coast (-9.81 m/s^2)
    float alt = 0.0f, vz = 0.0f;
    const float dt = 0.01f;
    daucus_apogee_reason_t trig = DAUCUS_APOGEE_NONE;
    float trig_t = 0.0f;
    float true_apogee_t = 0.0f;
    float true_peak_alt = 0.0f;

    for (int step = 1; step <= 2000; step++) {
        const float t = step * dt;
        const float a = (t <= 2.0f) ? 40.0f : -9.81f;
        const float acc_g = (t <= 2.0f) ? 5.08f : 0.05f;
        vz  += a * dt;
        alt += vz * dt;
        if (alt > true_peak_alt) {
            true_peak_alt = alt;
            true_apogee_t = t;
        }
        daucus_apogee_reason_t r = daucus_apogee_step(&ap, &cfg, alt, vz, acc_g, t, (uint32_t)(step * 10));
        if (r != DAUCUS_APOGEE_NONE && trig == DAUCUS_APOGEE_NONE) {
            trig = r;
            trig_t = t;
            break;
        }
    }

    CHECK(trig == DAUCUS_APOGEE_PRIMARY, "Nominal flight must trigger PRIMARY apogee");
    CHECK(trig_t > true_apogee_t && (trig_t - true_apogee_t) < 0.8f,
          "Apogee trigger should occur within 0.8 s after true peak");
    CHECK(std::fabs(ap.max_alt_m - true_peak_alt) < 0.5f, "Max altitude tracked accurately");
}

static void test_apogee_burnout_lockout_and_timeout(void)
{
    daucus_apogee_t ap;
    daucus_apogee_reset(&ap);

    daucus_apogee_cfg_t cfg = {};
    cfg.min_time_s    = 1.5f;
    cfg.min_alt_m     = 10.0f;
    cfg.drop_m        = 1.5f;
    cfg.vz_thresh_mps = 0.5f;
    cfg.hold_ms       = 150;
    cfg.backup_s      = 12.0f;

    // Under 4g thrust, even if baro glitches down by 10 m, must NOT deploy
    ap.max_alt_m = 50.0f;
    for (uint32_t ms = 2000; ms <= 2500; ms += 20) {
        auto r = daucus_apogee_step(&ap, &cfg, 35.0f, -1.0f, 4.0f, ms * 1e-3f, ms);
        CHECK(r == DAUCUS_APOGEE_NONE, "Must inhibit apogee during high-G motor burn");
    }

    // Backup timer fires at 12.0 s even if baro stuck
    auto r_to = daucus_apogee_step(&ap, &cfg, 50.0f, 5.0f, 1.0f, 12.1f, 12100);
    CHECK(r_to == DAUCUS_APOGEE_TIMEOUT, "Backup timer must trigger TIMEOUT apogee");
}

static void test_protocol_and_params(void)
{
    // LoRa telemetry packet CRC
    daucus_tlm_t tlm = {};
    tlm.seq = 42;
    tlm.state = DAUCUS_ST_ASCENT;
    tlm.alt_cm = 12345;
    daucus_tlm_seal(&tlm);
    CHECK(daucus_tlm_valid(&tlm) == 1, "Valid sealed telemetry packet");
    tlm.alt_cm ^= 0x01;
    CHECK(daucus_tlm_valid(&tlm) == 0, "Corrupted telemetry packet must fail CRC");

    // LittleFS log record CRC
    daucus_log_rec_t rec = {};
    rec.state = DAUCUS_ST_APOGEE;
    rec.pz = 321.5f;
    daucus_log_seal(&rec);
    CHECK(daucus_log_valid(&rec) == 1, "Valid sealed log record");
    rec.state = 0;
    CHECK(daucus_log_valid(&rec) == 0, "Corrupted log record must fail CRC");

    // I2C Experiment command & status CRC
    daucus_exp_cmd_t cmd = {};
    cmd.cmd = DAUCUS_EXP_CMD_START;
    cmd.seq = 7;
    daucus_exp_cmd_seal(&cmd);
    CHECK(daucus_exp_cmd_valid(&cmd) == 1, "Valid experiment command");
    cmd.seq = 8;
    CHECK(daucus_exp_cmd_valid(&cmd) == 0, "Corrupted experiment command must fail CRC");

    daucus_exp_status_t st = {};
    st.flags = DAUCUS_EXP_FL_ADC1_OK | DAUCUS_EXP_FL_FLASH_OK;
    st.rms_uv[0] = 350;
    daucus_exp_status_seal(&st);
    CHECK(daucus_exp_status_valid(&st) == 1, "Valid experiment status");
    st.rms_uv[0] = 351;
    CHECK(daucus_exp_status_valid(&st) == 0, "Corrupted experiment status must fail CRC");

    // Parameters defaults, lookup, clamp, validation
    daucus_params_t p;
    daucus_params_defaults(&p);
    CHECK(daucus_params_valid(&p) == 1, "Default params valid");
    int id = daucus_param_find("srv.deploy_us");
    CHECK(id == DAUCUS_P_SRV_DEPLOY_US, "Param lookup by key");
    CHECK(daucus_param_set(&p, id, 9999.0f) == 1, "Param set succeeds");
    CHECK(p.v[id] == 2500.0f, "Param set clamps to max_val");
    CHECK(daucus_params_valid(&p) == 1, "Param table stays valid after set");
}

static void test_tvc_controller(void)
{
    daucus_tvc_t t;
    daucus_tvc_reset(&t);

    daucus_tvc_cfg_t cfg = {};
    cfg.kp         = 0.8f;
    cfg.ki         = 0.4f;
    cfg.kd         = 0.15f;
    cfg.max_deg    = 7.0f;
    cfg.i_max_deg  = 3.0f;
    cfg.min_g      = 1.5f;
    cfg.mount_mode = 0; // -Y nose

    // Rocket standing upright: body -Y -> pad +Z, body +X -> pad +X, body +Z -> pad +Y
    const float R_up[3][3] = {
        { 1.0f,  0.0f, 0.0f },
        { 0.0f,  0.0f, 1.0f },
        { 0.0f, -1.0f, 0.0f }
    };
    const float w0[3] = { 0.0f, 0.0f, 0.0f };
    daucus_tvc_step(&t, &cfg, R_up, w0, 4.0f, 1, 0.005f, 100);
    CHECK(t.active == 1, "TVC active during high-G ascent");
    CHECK(std::fabs(t.err_x_deg) < 0.01f && std::fabs(t.err_y_deg) < 0.01f, "Zero error when upright");
    CHECK(std::fabs(t.cmd_x_deg) < 0.01f && std::fabs(t.cmd_y_deg) < 0.01f, "Zero gimbal cmd when upright");

    // Tilt nose by +10 deg about body +X axis -> error about X should be -10 deg
    const float th = 10.0f * DAUCUS_DEG_TO_RAD;
    const float c = std::cos(th), s = std::sin(th);
    // R = R_up * Rx(+th)
    const float R_tilt[3][3] = {
        { 1.0f,  0.0f,  0.0f },
        { 0.0f,   s,     c   },
        { 0.0f,  -c,     s   }
    };
    daucus_tvc_step(&t, &cfg, R_tilt, w0, 4.0f, 1, 0.005f, 105);
    CHECK(std::fabs(t.err_x_deg + 10.0f) < 0.1f, "10 deg tilt produces -10 deg body X error");
    CHECK(t.cmd_x_deg <= -6.99f && t.cmd_x_deg >= -7.01f, "Output saturates cleanly at -max_deg");

    // Burnout debounce: accel drops below min_g for >= 200 ms -> centers gimbal
    daucus_tvc_step(&t, &cfg, R_tilt, w0, 0.4f, 1, 0.005f, 200);
    CHECK(t.active == 1, "TVC stays active during brief low-g transient");
    daucus_tvc_step(&t, &cfg, R_tilt, w0, 0.4f, 1, 0.005f, 450);
    CHECK(t.active == 0 && t.cmd_x_deg == 0.0f && t.cmd_y_deg == 0.0f, "TVC centers cleanly after burnout");

    // Servo conversion with sign
    CHECK(daucus_tvc_deg_to_us(4.0f, 1500.0f, 25.0f,  1.0f) == 1600, "TVC deg->us +sign");
    CHECK(daucus_tvc_deg_to_us(4.0f, 1500.0f, 25.0f, -1.0f) == 1400, "TVC deg->us -sign");
}

static bool nmea_send(DaucusNmea &n, const char *body, uint32_t ms, uint8_t cs_error = 0)
{
    uint8_t cs = cs_error;
    for (const char *p = body; *p; p++) cs ^= (uint8_t)*p;
    char line[128];
    std::snprintf(line, sizeof(line), "$%s*%02X\r\n", body, cs);
    bool news = false;
    for (const char *p = line; *p; p++) news |= n.feed(*p, ms);
    return news;
}

static void test_nmea(void)
{
    static const char GGA[] = "GNGGA,120000.000,4911.7030,N,01636.4100,E,1,09,1.2,210.5,M,43.0,M,,";
    static const char RMC[] = "GNRMC,120000.000,A,4911.7030,N,01636.4100,E,10.0,90.0,241226,,,A";
    DaucusNmea n;
    n.begin();
    // Receivers that send RMC first: must pair by UTC time, not by arrival order
    CHECK(!nmea_send(n, RMC, 100), "RMC alone has no sats/altitude yet");
    CHECK(nmea_send(n, GGA, 110) && n.fix().t_ms == 110, "GGA after RMC completes the epoch");
    CHECK(!nmea_send(n, "GNRMC,120000.200,A,4911.7031,N,01636.4100,E,10.0,90.0,241226,,,A", 300),
          "RMC of the next epoch must not reuse the previous position");
    n.begin();
    CHECK(!nmea_send(n, GGA, 1000), "GGA must wait for the RMC of the same epoch");
    CHECK(nmea_send(n, RMC, 1010), "RMC completes the epoch");
    CHECK(n.fix().valid && n.fix().fix == 3 && n.fix().sats == 9, "fix quality");
    CHECK(std::abs(n.fix().lat_1e7 - 491950500) <= 1, "latitude");
    CHECK(std::abs(n.fix().lon_1e7 - 166068333) <= 1, "longitude");
    CHECK(std::fabs(n.fix().vel_e - 5.14444f) < 1e-3f && std::fabs(n.fix().vel_n) < 1e-3f, "velocity");
    CHECK(n.fix().t_ms == 1010 && n.fix().hdop_x10 == 12, "time stamp & HDOP");

    CHECK(!nmea_send(n, "GNGGA,120000.200,4999.7030,N,01636.4100,E,1,09,1.2,210.5,M,43.0,M,,", 1200, 0x01),
          "corrupted sentence is ignored");
    CHECK(n.bad_count() == 1 && std::abs(n.fix().lat_1e7 - 491950500) <= 1, "corrupted position not used");
    CHECK(!nmea_send(n, RMC, 9000), "RMC must not revive an old GGA position");

    CHECK(nmea_send(n, "GNRMC,120001.000,V,,,,,,,241226,,,N", 9100) && !n.fix().valid, "RMC V = fix lost");
    for (const char *p = "$GNGGA,1,2,3\r\n$\r\n$*\r\n$GNRMC*\r\n"; *p; p++)
        CHECK(!n.feed(*p, 9200), "garbage is ignored");
}

/** IMU dies during the burn: apogee has to come from the barometer alone. */
static void test_apogee_without_imu(void)
{
    daucus_kf_t k;
    daucus_kf_reset(&k, 0.0f, 0.0f, 0.5f, 0.5f, 0.5f);
    daucus_apogee_t ap;
    daucus_apogee_reset(&ap);
    daucus_apogee_cfg_t cfg = {};
    cfg.min_time_s = 1.5f; cfg.min_alt_m = 10.0f; cfg.drop_m = 1.5f;
    cfg.vz_thresh_mps = 0.5f; cfg.hold_ms = 150; cfg.backup_s = 0.0f;   // no timer to help

    float alt = 0.0f, vz = 0.0f, t_apo = 0.0f, t_trig = 0.0f;
    std::srand(1);
    for (int i = 1; i <= 750 && t_trig == 0.0f; i++) {                  // 50 Hz, 15 s
        const float t = i * 0.02f;
        const float a = (t <= 1.5f) ? 50.0f : -9.81f;
        vz += a * 0.02f; alt += vz * 0.02f;
        if (vz <= 0.0f && t_apo == 0.0f) t_apo = t;
        if (t < 0.8f) daucus_kf_predict(&k, a, 0.02f, 0.35f, 0.02f);
        else          daucus_kf_predict(&k, 0.0f, 0.02f, DAUCUS_KF_NO_IMU_PSD, 0.0f);
        const float noise = ((float)(std::rand() % 1000) / 500.0f - 1.0f) * 0.5f;
        daucus_kf_correct(&k, 0, alt + noise, 0.45f * 0.45f, 5.0f);
        if (daucus_apogee_step(&ap, &cfg, k.x[0], k.x[1], 1.0f, t, (uint32_t)(i * 20)) != DAUCUS_APOGEE_NONE)
            t_trig = t;
    }
    CHECK(t_trig > t_apo && t_trig < t_apo + 1.5f, "apogee without IMU within 1.5 s after the real one");
}

int main(void)
{
    test_nmea();
    test_apogee_without_imu();
    test_kf_predict_and_correct();
    test_apogee_detector_nominal_flight();
    test_apogee_burnout_lockout_and_timeout();
    test_protocol_and_params();
    test_tvc_controller();

    if (s_fails == 0) {
        std::printf("ALL DAUCUS HOST TESTS PASSED\n");
        return 0;
    }
    std::fprintf(stderr, "%d test(s) FAILED\n", s_fails);
    return 1;
}
