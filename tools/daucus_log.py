#!/usr/bin/env python3
"""
Daucus — Flight & Flutter Experiment Binary Log Decoder / CSV Exporter

Decodes:
  1. Daucus_FC LittleFS flight logs (64-byte daucus_log_rec_t records)
  2. Experiment_Flutter W25Q64 logs (24-byte daucus_exp_rec_t records in 256-B pages)

Usage:
  python tools/daucus_log.py flt_001.bin -o flight1.csv
  python tools/daucus_log.py --exp exp_dump.bin -o flutter1.csv
"""
from __future__ import annotations

import argparse
import csv
import math
import struct
import sys

LOG_REC_FMT_V1 = "<BBHI9f4h2iI2H2BH"
LOG_REC_SIZE_V1 = struct.calcsize(LOG_REC_FMT_V1)
assert LOG_REC_SIZE_V1 == 72

LOG_REC_FMT = "<BBHI9f4h2iI2H2B2hH"
LOG_REC_SIZE = struct.calcsize(LOG_REC_FMT)
assert LOG_REC_SIZE == 76

EXP_REC_FMT = "<BBHI4i"
EXP_REC_SIZE = struct.calcsize(EXP_REC_FMT)
assert EXP_REC_SIZE == 24

STATE_NAMES = {
    0: "BOOT", 1: "IDLE", 2: "ARMED", 3: "ASCENT", 4: "APOGEE",
    5: "DESCENT", 6: "LANDED", 7: "TEST", 8: "ERROR",
}


def crc16_ccitt(data: bytes) -> int:
    crc = 0xFFFF
    for b in data:
        crc ^= b << 8
        for _ in range(8):
            if crc & 0x8000:
                crc = ((crc << 1) ^ 0x1021) & 0xFFFF
            else:
                crc = (crc << 1) & 0xFFFF
    return crc


def decode_flight_record(raw: bytes) -> dict | None:
    if len(raw) == LOG_REC_SIZE and raw[0] == 0xD2:
        if crc16_ccitt(raw[:-2]) != struct.unpack_from("<H", raw, LOG_REC_SIZE - 2)[0]:
            return None
        u = struct.unpack(LOG_REC_FMT, raw)
        tvc_x, tvc_y = u[24] * 0.1, u[25] * 0.1
    elif len(raw) == LOG_REC_SIZE_V1 and raw[0] == 0xD1:
        if crc16_ccitt(raw[:-2]) != struct.unpack_from("<H", raw, LOG_REC_SIZE_V1 - 2)[0]:
            return None
        u = struct.unpack(LOG_REC_FMT_V1, raw)
        tvc_x, tvc_y = 0.0, 0.0
    else:
        return None
    qx, qy, qz = u[13] / 32767.0, u[14] / 32767.0, u[15] / 32767.0
    qw = math.sqrt(max(0.0, 1.0 - qx * qx - qy * qy - qz * qz))
    return {
        "t_ms": u[3],
        "t_s": u[3] * 1e-3,
        "state": u[1],
        "state_name": STATE_NAMES.get(u[1], str(u[1])),
        "flags": u[2],
        "px": u[4], "py": u[5], "pz": u[6],
        "vx": u[7], "vy": u[8], "vz": u[9],
        "ax": u[10], "ay": u[11], "az": u[12],
        "qw": qw, "qx": qx, "qy": qy, "qz": qz,
        "temp_c": u[16] * 0.1,
        "lat_deg": u[17] * 1e-7,
        "lon_deg": u[18] * 1e-7,
        "pressure_pa": u[19],
        "exp_rms_uv": u[20],
        "exp_freq_hz": u[21] * 0.1,
        "gps_sats": u[22],
        "servo_deployed": u[23],
        "tvc_x_deg": tvc_x,
        "tvc_y_deg": tvc_y,
    }


def decode_flight_bytes(blob: bytes) -> list[dict]:
    rec_sz = LOG_REC_SIZE_V1 if (blob and blob[0] == 0xD1) else LOG_REC_SIZE
    rows = []
    for off in range(0, len(blob) - rec_sz + 1, rec_sz):
        r = decode_flight_record(blob[off:off + rec_sz])
        if r is not None:
            rows.append(r)
    return rows


def decode_exp_page(page: bytes) -> list[dict]:
    rows = []
    for off in range(0, len(page) - EXP_REC_SIZE + 1, EXP_REC_SIZE):
        chunk = page[off:off + EXP_REC_SIZE]
        if chunk[0] != 0xF1:
            break
        _, st, seq, t_us, c0, c1, c2, c3 = struct.unpack(EXP_REC_FMT, chunk)
        rows.append({
            "seq": seq,
            "t_us": t_us,
            "t_s": t_us * 1e-6,
            "state": st,
            "state_name": STATE_NAMES.get(st, str(st)),
            "ch0_uv": c0, "ch1_uv": c1, "ch2_uv": c2, "ch3_uv": c3,
        })
    return rows


def decode_exp_bytes(blob: bytes) -> list[dict]:
    rows = []
    for off in range(0, len(blob) - 255, 256):
        rows.extend(decode_exp_page(blob[off:off + 256]))
    return rows


def write_csv(rows: list[dict], path: str) -> None:
    if not rows:
        return
    with open(path, "w", newline="", encoding="utf-8") as f:
        w = csv.DictWriter(f, fieldnames=list(rows[0].keys()))
        w.writeheader()
        w.writerows(rows)


def main() -> int:
    ap = argparse.ArgumentParser(description="Decode Daucus flight or flutter experiment logs to CSV")
    ap.add_argument("input", help="Binary log file (.bin)")
    ap.add_argument("-o", "--output", help="Output CSV path")
    ap.add_argument("--exp", action="store_true", help="Decode Experiment_Flutter W25Q64 dump")
    args = ap.parse_args()

    blob = open(args.input, "rb").read()
    rows = decode_exp_bytes(blob) if args.exp else decode_flight_bytes(blob)
    if not rows:
        print("No valid records found.", file=sys.stderr)
        return 1

    out = args.output or (args.input.rsplit(".", 1)[0] + ".csv")
    write_csv(rows, out)
    print(f"Decoded {len(rows)} records -> {out}")
    if not args.exp:
        max_h = max(r["pz"] for r in rows)
        t0, t1 = rows[0]["t_s"], rows[-1]["t_s"]
        print(f"Duration: {t1 - t0:.2f} s | Max altitude: {max_h:.2f} m")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
