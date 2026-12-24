// =====================================================================
//  Daucus Flight Computer — LK76 GPS NMEA parser (GGA + RMC)
//
//  No Arduino dependency so it is unit-tested on a workstation
//  (see test/test_daucus.cpp).
//
//  - Every sentence must carry a valid *XX checksum. A flipped digit in the
//    latitude would otherwise be a perfectly plausible wrong position.
//  - One fix is reported per epoch: GGA brings position / sats / HDOP, RMC
//    brings velocity, and the fix is complete when both carry the same UTC
//    time. Receivers differ in which one they send first, and pairing by
//    arrival order would stamp the previous position with the current time.
// =====================================================================
#ifndef DAUCUS_NMEA_H
#define DAUCUS_NMEA_H

#include <stdint.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>

struct GpsFix {
    int32_t  lat_1e7;
    int32_t  lon_1e7;
    float    alt_msl_m;
    float    vel_e;        // m/s
    float    vel_n;        // m/s
    uint8_t  sats;
    uint8_t  fix;          // 0=none, 2=2D, 3=3D
    uint8_t  hdop_x10;
    uint32_t t_ms;         // arrival time of the completed fix
    bool     valid;
};

class DaucusNmea {
public:
    void begin(void)
    {
        _n = 0;
        _bad = 0;
        _gga_ok = _rmc_ok = false;
        _gga_t[0] = _rmc_t[0] = '\0';
        memset(&_fix, 0, sizeof(_fix));
    }

    /** Feed one character. Returns true when fix() has news worth publishing. */
    bool feed(char c, uint32_t now_ms)
    {
        if (c == '$') { _n = 0; _buf[_n++] = c; return false; }
        if (_n == 0)  return false;
        if (c == '\r' || c == '\n') {
            _buf[_n] = '\0';
            const bool news = parse(now_ms);
            _n = 0;
            return news;
        }
        if (_n < sizeof(_buf) - 1u) _buf[_n++] = c;
        else                        _n = 0;
        return false;
    }

    const GpsFix &fix(void) const { return _fix; }
    uint32_t bad_count(void) const { return _bad; }

private:
    char     _buf[110];
    uint8_t  _n = 0;
    bool     _gga_ok = false;
    bool     _rmc_ok = false;
    char     _gga_t[12] = { 0 };   // UTC field of the last GGA / RMC
    char     _rmc_t[12] = { 0 };
    uint32_t _bad = 0;
    GpsFix   _fix = {};

    static int hex_val(char c)
    {
        if (c >= '0' && c <= '9') return c - '0';
        if (c >= 'A' && c <= 'F') return c - 'A' + 10;
        if (c >= 'a' && c <= 'f') return c - 'a' + 10;
        return -1;
    }

    bool checksum_ok(void) const
    {
        uint8_t cs = 0;
        uint8_t i  = 1;
        while (i < _n && _buf[i] != '*') cs ^= (uint8_t)_buf[i++];
        if (i + 2 >= _n) return false;           // no "*XX" tail
        const int hi = hex_val(_buf[i + 1]), lo = hex_val(_buf[i + 2]);
        return hi >= 0 && lo >= 0 && cs == (uint8_t)((hi << 4) | lo);
    }

    uint8_t split(char *f[], uint8_t maxf)
    {
        uint8_t n = 0;
        char *p = _buf;
        f[n++] = p;
        while (*p && n < maxf) {
            if (*p == ',')      { *p = '\0'; f[n++] = p + 1; }
            else if (*p == '*') { *p = '\0'; break; }
            p++;
        }
        return n;
    }

    static int32_t parse_coord(const char *s, char hemi, uint8_t ddig)
    {
        if (strlen(s) <= ddig) return 0;
        char db[4] = { 0, 0, 0, 0 };
        for (uint8_t i = 0; i < ddig; i++) db[i] = s[i];
        double val = (double)atoi(db) + atof(s + ddig) / 60.0;
        if (hemi == 'S' || hemi == 'W') val = -val;
        return (int32_t)lrint(val * 1e7);
    }

    static void copy_time(char (&dst)[12], const char *src)
    {
        strncpy(dst, src, sizeof(dst) - 1u);
        dst[sizeof(dst) - 1u] = '\0';
    }

    /** Publish once GGA and RMC of the same epoch are both in. */
    bool complete(uint32_t now_ms)
    {
        if (!_gga_ok || !_rmc_ok || !_gga_t[0] || strcmp(_gga_t, _rmc_t) != 0) return false;
        _gga_ok = _rmc_ok = false;                // each epoch is used once
        _fix.fix   = (_fix.sats >= 4) ? 3u : 2u;
        _fix.valid = true;
        _fix.t_ms  = now_ms;
        return true;
    }

    bool lost(void)
    {
        _fix.fix   = 0;
        _fix.valid = false;
        return true;
    }

    bool parse(uint32_t now_ms)
    {
        if (_n < 7) return false;
        if (!checksum_ok()) { _bad++; return false; }
        char *f[20];
        const uint8_t nf = split(f, 20);
        if (nf < 9 || strlen(f[0]) < 6) return false;
        const char *type = f[0] + 3;

        if (!strncmp(type, "GGA", 3) && nf >= 10) {
            const int q = atoi(f[6]);
            _fix.sats     = (uint8_t)atoi(f[7]);
            _fix.hdop_x10 = (uint8_t)lrintf(fminf(255.0f, fmaxf(0.0f, (float)atof(f[8]) * 10.0f)));
            _gga_ok = (q > 0 && *f[2] && *f[4]);
            if (!_gga_ok) return lost();
            _fix.lat_1e7   = parse_coord(f[2], f[3][0], 2);
            _fix.lon_1e7   = parse_coord(f[4], f[5][0], 3);
            _fix.alt_msl_m = (float)atof(f[9]);
            copy_time(_gga_t, f[1]);
            return complete(now_ms);
        }
        if (!strncmp(type, "RMC", 3)) {
            _rmc_ok = (f[2][0] == 'A');
            if (!_rmc_ok) return lost();
            const float spd = (float)atof(f[7]) * 0.514444f;
            const float crs = (float)atof(f[8]) * 0.017453292519943295f;
            _fix.vel_e = spd * sinf(crs);
            _fix.vel_n = spd * cosf(crs);
            copy_time(_rmc_t, f[1]);
            return complete(now_ms);
        }
        return false;
    }
};

#endif // DAUCUS_NMEA_H
