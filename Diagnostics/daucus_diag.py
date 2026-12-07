#!/usr/bin/env python3
"""
Daucus — Diagnostická a telemetrická konzole (PyQt6, VoltinoLabs design)

Jedna aplikace pro všechny tři desky projektu Daucus:
  1. Daucus_FC (USB)          — kompletní diagnostika, 3D orientace, servo padáku,
                                kalibrace IMU/rampy, parametry, stažení letů z LittleFS,
                                ovládání I2C experimentální desky (0x42).
  2. Ground_Receiver (USB)    — živá LoRa 433 MHz telemetrie za letu (poloha, výška,
                                rychlost, GPS, padák, flutter, RSSI/SNR, záznam CSV).
  3. Experiment_Flutter (USB) — přímé testování tenzometrů ADS1220 a stažení
                                vysokorychlostního záznamu z 8 MB W25Q64 flash.

Spuštění:
    pip install -r Diagnostics/requirements.txt
    python Diagnostics/daucus_diag.py
    python Diagnostics/daucus_diag.py --port COM5
    python Diagnostics/daucus_diag.py --demo
"""
from __future__ import annotations

import argparse
import csv
import importlib.util
import json
import math
import os
import queue
import random
import sys
import threading
import time

from PyQt6 import QtCore, QtGui, QtWidgets
from PyQt6.QtCore import Qt, pyqtSignal

try:
    import serial
    import serial.tools.list_ports
except ImportError:
    serial = None

try:
    import numpy as np
except ImportError:
    np = None

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)

from daucus_widgets import (
    QSS, Card, RocketView, TiltBubble, PadMap, StripChart,
    button, chip, label, set_chip, attitude_summary, pad_quaternion,
)
from diag_tvc import TvcSimTab
try:
    from calib_fit import fit_accel, fit_mag, sphere_coverage
except ImportError:
    fit_accel = fit_mag = sphere_coverage = None

# Load shared binary log decoder from tools/daucus_log.py
_log_spec = importlib.util.spec_from_file_location(
    "daucus_log", os.path.join(HERE, "..", "tools", "daucus_log.py")
)
dlog = importlib.util.module_from_spec(_log_spec)
_log_spec.loader.exec_module(dlog)

APP_NAME = "Daucus · Diagnostika"

STATE_NAMES = {
    0: "BOOT", 1: "IDLE", 2: "ARMED", 3: "ASCENT", 4: "APOGEE",
    5: "DESCENT", 6: "LANDED", 7: "TEST", 8: "ERROR",
}
STATE_CZ = {
    0: "start", 1: "na rampě (bezpečno)", 2: "ZASTRČENO – připraveno ke startu",
    3: "stoupání", 4: "APOGEUM (vypuštění padáku)", 5: "sestup na padáku",
    6: "PŘISTÁNO (vyhledávání)", 7: "TEST režim", 8: "CHYBA senzorů",
}

FL_IMU      = 1 << 0
FL_BARO     = 1 << 1
FL_MAG      = 1 << 2
FL_GPS_FIX  = 1 << 3
FL_INS_FULL = 1 << 4
FL_LORA     = 1 << 5
FL_FLASH    = 1 << 6
FL_LOGGING  = 1 << 7
FL_EXP_OK   = 1 << 8
FL_EXP_REC  = 1 << 9
FL_CHUTE    = 1 << 10
FL_TRH_IN   = 1 << 11
FL_TVC_EN   = 1 << 14
FL_TVC_ACT  = 1 << 15

GAIN_LABELS = ["1×", "2×", "4×", "8×", "16×", "32×", "64×", "128×"]
RATE_LABELS = ["40 SPS", "90 SPS", "180 SPS", "350 SPS", "660 SPS", "1200 SPS", "2000 SPS (Turbo)"]

PARAM_HELP = {
    "flt.launch_g":        "Práh zrychlení pro detekci startu [g].",
    "flt.launch_alt_m":    "Záložní práh výšky pro detekci startu [m].",
    "flt.apogee_min_s":    "Minimální doba letu před povolením apogea [s].",
    "flt.apogee_min_alt":  "Minimální dosažená výška pro uznání apogea [m].",
    "flt.apogee_drop_m":   "Pokles výšky pod maximum pro potvrzení apogea [m].",
    "flt.apogee_vz_mps":   "Práh vertikální rychlosti pro apogeum [m/s].",
    "flt.apogee_hold_ms":  "Jak dlouho musí podmínka apogea trvat [ms].",
    "flt.apogee_backup_s": "Záložní časovač vypuštění padáku od startu [s] (0 = vypnuto).",
    "flt.landed_hold_s":   "Doba klidu po dopadu pro přepnutí do LANDED [s].",
    "flt.trh_mode":        "Režim trhací pojistky (GPIO26): 0=vyp, 1=detekce startu, 2=RBF zastrčení.",
    "srv.pin":             "GPIO pin padákového serva: 9/7 (klasika), 28/27 (TVC režim), 0=bez serva.",
    "srv.lock_us":         "Šířka pulzu serva v poloze ZAJIŠTĚNO [µs].",
    "srv.deploy_us":       "Šířka pulzu serva v poloze VYPUŠTĚNO [µs].",
    "srv.aux_lock_us":     "Pomocné servo: zajištěno [µs].",
    "srv.aux_deploy_us":   "Pomocné servo: vypuštěno [µs].",
    "srv.hold_s":          "Jak dlouho po přistání držet servo pod napětím [s] (0 = stále).",
    "tvc.enable":          "1 = režim TVC rakety (GPIO9=TVC X, GPIO7=TVC Y, padák na srv.pin=28/27/0).",
    "tvc.kp":              "Proporcionální zisk PID regulátoru TVC [° trysky / ° náklonu].",
    "tvc.ki":              "Integrační zisk PID regulátoru TVC [1/s] (vyrovnává nesouosost tahu).",
    "tvc.kd":              "Derivační zisk PID regulátoru TVC [s] (tlumí úhlovou rychlost z gyra).",
    "tvc.max_deg":         "Maximální výchylka trysky TVC v každé ose [°].",
    "tvc.i_max_deg":       "Omezení integrační složky (anti-windup) [°].",
    "tvc.min_g":           "Minimální zrychlení pro aktivní TVC řízení [g] (pod ním se tryska vycentruje).",
    "tvc.x_trim_us":       "Středový (neutrální) pulz serva TVC X (GPIO9) [µs].",
    "tvc.y_trim_us":       "Středový (neutrální) pulz serva TVC Y (GPIO7) [µs].",
    "tvc.us_per_deg":      "Převod µs pulzu serva na 1° skutečné výchylky trysky.",
    "tvc.x_sign":          "Znaménko osy TVC X (+1 nebo −1). ŠPATNÉ ZNAMÉNKO = KLADNÁ ZPĚTNÁ VAZBA!",
    "tvc.y_sign":          "Znaménko osy TVC Y (+1 nebo −1). ŠPATNÉ ZNAMÉNKO = KLADNÁ ZPĚTNÁ VAZBA!",
    "tvc.target_x_deg":    "Cílový náklon rakety na východ [°] (0 = svisle).",
    "tvc.target_y_deg":    "Cílový náklon rakety na sever [°] (0 = svisle).",
    "nav.gps_latency_ms":  "Zpoždění GPS LK76 pro dopřednou kompenzaci v Kalmanu [ms].",
    "nav.pad_lat_deg":     "Zeměpisná šířka rampy [°] (0 = automaticky při zastrčení).",
    "nav.pad_lon_deg":     "Zeměpisná délka rampy [°] (0 = automaticky při zastrčení).",
    "nav.mag_decl_deg":    "Magnetická deklinace lokality [° východně] (ČR ≈ 5.6°).",
    "nav.mount_mode":      "Orientace desky TriSensePro (0 = -Y nahoru, 1 = +Z, 2 = +Y, 3 = +X).",
    "lora.freq_mhz":       "Nosná frekvence LoRa Ra-02 [MHz] (výchozí 433.0).",
    "lora.tx_dbm":         "Vysílací výkon LoRa [dBm] (Ra-02 max 18 dBm).",
    "lora.flight_hz":      "Frekvence telemetrie LoRa za letu [Hz].",
    "lora.ground_hz":      "Frekvence telemetrie LoRa na zemi / po přistání [Hz].",
    "exp.auto_rec":        "1 = automaticky spustit a zastavit experimentální desku s letem.",
    "exp.gain_code":       "Výchozí zesílení ADS1220 (0..7 = 1×..128×, 5 = 32×).",
    "exp.rate_code":       "Výchozí rychlost ADS1220 Turbo (0..6, 6 = 2000 SPS).",
}


# ===========================================================================
#  Serial link thread + Demo flight simulator
# ===========================================================================
class SerialWorker(QtCore.QObject):
    line_rx = pyqtSignal(str)
    status_changed = pyqtSignal(bool, str)

    def __init__(self):
        super().__init__()
        self._stop = threading.Event()
        self._tx = queue.Queue()
        self._thread: threading.Thread | None = None
        self._demo = False

    def start_serial(self, port: str, baud: int = 115200):
        self.stop()
        self._demo = False
        self._stop.clear()
        self._thread = threading.Thread(target=self._run_serial, args=(port, baud), daemon=True)
        self._thread.start()

    def start_demo(self):
        self.stop()
        self._demo = True
        self._stop.clear()
        self._thread = threading.Thread(target=self._run_demo, daemon=True)
        self._thread.start()

    def stop(self):
        self._stop.set()
        if self._thread and self._thread.is_alive():
            self._thread.join(timeout=1.0)
        self._thread = None

    def send(self, cmd: str):
        self._tx.put(cmd.strip())

    def _run_serial(self, port: str, baud: int):
        if serial is None:
            self.status_changed.emit(False, "Chybí pyserial")
            return
        try:
            ser = serial.Serial(port, baud, timeout=0.05)
        except Exception as e:
            self.status_changed.emit(False, f"Nelze otevřít {port}: {e}")
            return
        self.status_changed.emit(True, f"Připojeno: {port}")
        self.send("PING")
        self.send("PARAM LIST")
        buf = bytearray()
        try:
            while not self._stop.is_set():
                while not self._tx.empty():
                    c = self._tx.get_nowait()
                    ser.write((c + "\n").encode("utf-8"))
                chunk = ser.read(512)
                if chunk:
                    buf.extend(chunk)
                    while b"\n" in buf:
                        raw, _, rest = buf.partition(b"\n")
                        buf = bytearray(rest)
                        line = raw.decode("utf-8", errors="replace").strip()
                        if line:
                            self.line_rx.emit(line)
        except Exception as e:
            self.status_changed.emit(False, f"Odpojeno ({e})")
        finally:
            try:
                ser.close()
            except Exception:
                pass
            self.status_changed.emit(False, "Odpojeno")

    def _run_demo(self):
        self.status_changed.emit(True, "DEMO simulace (bez HW)")
        self.line_rx.emit("OK PONG Daucus_FC fw=110")
        t0 = time.monotonic()
        st = 1  # IDLE
        t_launch = None
        srv1, srv2 = 1500, 1500
        dep = 0
        exp_rec = 0
        raw_on = False
        lora_n = 0
        max_h = 0.0
        tvc_x, tvc_y = 0.0, 0.0
        params = {
            "flt.launch_g": (3.0, 3.0, 1.5, 15.0),
            "flt.apogee_min_s": (1.5, 1.5, 0.3, 10.0),
            "flt.apogee_min_alt": (10.0, 10.0, 1.0, 200.0),
            "flt.apogee_drop_m": (1.5, 1.5, 0.3, 20.0),
            "flt.apogee_vz_mps": (0.5, 0.5, -5.0, 5.0),
            "flt.apogee_backup_s": (20.0, 20.0, 0.0, 120.0),
            "flt.trh_mode": (1.0, 1.0, 0.0, 2.0),
            "srv.pin": (28.0, 9.0, 0.0, 28.0),
            "srv.lock_us": (1000.0, 1000.0, 500.0, 2500.0),
            "srv.deploy_us": (2000.0, 2000.0, 500.0, 2500.0),
            "tvc.enable": (1.0, 0.0, 0.0, 1.0),
            "tvc.kp": (0.72, 0.60, 0.0, 10.0),
            "tvc.ki": (0.48, 0.15, 0.0, 10.0),
            "tvc.kd": (0.19, 0.12, 0.0, 5.0),
            "tvc.max_deg": (7.0, 7.0, 1.0, 20.0),
            "tvc.i_max_deg": (3.0, 3.0, 0.0, 15.0),
            "tvc.min_g": (1.5, 1.5, 0.5, 5.0),
            "tvc.x_trim_us": (1500.0, 1500.0, 800.0, 2200.0),
            "tvc.y_trim_us": (1500.0, 1500.0, 800.0, 2200.0),
            "tvc.us_per_deg": (25.0, 25.0, 2.0, 120.0),
            "tvc.x_sign": (1.0, 1.0, -1.0, 1.0),
            "tvc.y_sign": (1.0, 1.0, -1.0, 1.0),
            "lora.freq_mhz": (433.0, 433.0, 430.0, 440.0),
            "lora.tx_dbm": (17.0, 17.0, 2.0, 20.0),
            "exp.auto_rec": (1.0, 1.0, 0.0, 1.0),
        }
        for k, (v, d, mn, mx) in params.items():
            self.line_rx.emit(f"P {k} {v} {d} {mn} {mx}")
        self.line_rx.emit("P END")

        while not self._stop.is_set():
            while not self._tx.empty():
                c = self._tx.get_nowait()
                if c == "ARM":
                    st, t_launch, dep, max_h, exp_rec = 2, time.monotonic() + 2.0, 0, 0.0, 1
                    srv1 = int(params["srv.lock_us"][0])
                    self.line_rx.emit("OK ARMED (demo start za 2 s)")
                elif c == "DISARM":
                    st, t_launch, dep, exp_rec, tvc_x, tvc_y = 1, None, 0, 0, 0.0, 0.0
                    self.line_rx.emit("OK IDLE")
                elif c.startswith("TEST"):
                    st = 7 if c.endswith("1") else 1
                    self.line_rx.emit(f"OK {c}")
                elif c == "SERVO LOCK":
                    srv1, dep = int(params["srv.lock_us"][0]), 0
                    self.line_rx.emit("OK SERVO LOCK")
                elif c == "SERVO DEPLOY":
                    srv1, dep = int(params["srv.deploy_us"][0]), 1
                    self.line_rx.emit("OK SERVO DEPLOY")
                elif c.startswith("TVC "):
                    parts = c.split()
                    if parts[1] == "CENTER":
                        tvc_x = tvc_y = 0.0
                    elif parts[1] == "CIRCLE":
                        tvc_x, tvc_y = 5.0, 0.0
                    elif len(parts) == 3:
                        tvc_x, tvc_y = float(parts[1]), float(parts[2])
                    self.line_rx.emit(f"OK {c}")
                elif c.startswith("SERVO "):
                    parts = c.split()
                    if len(parts) == 3:
                        if parts[1] == "1":
                            srv1 = int(parts[2])
                        else:
                            srv2 = int(parts[2])
                        self.line_rx.emit(f"OK {c}")
                elif c.startswith("RAW "):
                    raw_on = c.endswith("1")
                    self.line_rx.emit(f"OK {c}")
                elif c == "CAL GYRO":
                    self.line_rx.emit("OK CAL GYRO 0.012 -0.008 0.004")
                elif c == "EXP START":
                    exp_rec = 1
                    self.line_rx.emit("OK EXP START")
                elif c == "EXP STOP":
                    exp_rec = 0
                    self.line_rx.emit("OK EXP STOP")
                elif c == "EXP TARE":
                    self.line_rx.emit("OK EXP TARE")
                elif c == "PARAM LIST":
                    for k, (v, d, mn, mx) in params.items():
                        self.line_rx.emit(f"P {k} {v} {d} {mn} {mx}")
                    self.line_rx.emit("P END")
                elif c.startswith("PARAM SET "):
                    _, _, k, v = c.split(maxsplit=3)
                    if k in params:
                        _, d, mn, mx = params[k]
                        params[k] = (float(v), d, mn, mx)
                        self.line_rx.emit(f"OK PARAM {k}={v}")
                elif c == "PARAM SAVE":
                    self.line_rx.emit("OK PARAM SAVED")
                elif c == "LOG LIST":
                    self.line_rx.emit('LOGINFO {"used_kb":42,"total_kb":1024,"rec_sz":76}')
                    self.line_rx.emit("LOGFILE flt_001.bin 22800 300")
                    self.line_rx.emit("LOGLIST END")
                else:
                    self.line_rx.emit(f"OK {c}")

            now = time.monotonic()
            t_ms = int((now - t0) * 1000)
            px = py = pz = vx = vy = vz = 0.0
            ag = 1.0
            tilt = 0.04 * math.sin(now * 0.7)
            az = 0.8
            tf_ms = 0
            flutter_amp = 12.0
            tvc_en = int(params["tvc.enable"][0] > 0.5)
            tvc_act = 0

            if st == 2 and t_launch and now >= t_launch:
                st = 3
            if st in (3, 4, 5) and t_launch:
                tf = now - t_launch
                tf_ms = int(tf * 1000)
                if tf < 2.2:  # motor burn (TVC active!)
                    ag = 6.2
                    vz = 52.0 * tf
                    pz = 0.5 * 52.0 * tf * tf
                    px = 0.8 * tf * tf
                    py = 0.5 * tf * tf
                    vx, vy = 1.6 * tf, 1.0 * tf
                    tilt = 0.07 * math.exp(-tf * 1.4) * math.cos(tf * 6.0)
                    if tvc_en:
                        tvc_act = 1
                        tvc_x = round(-3.5 * math.exp(-tf * 1.3) * math.cos(tf * 6.0) + 0.6, 2)
                        tvc_y = round(2.0 * math.exp(-tf * 1.5) * math.sin(tf * 5.0), 2)
                    flutter_amp = 420.0 if tf > 1.2 else 110.0
                elif tf < 10.5:  # coast to apogee
                    tc = tf - 2.2
                    tvc_x = tvc_y = 0.0
                    vz = 114.4 - 13.8 * tc
                    pz = 125.8 + 114.4 * tc - 6.9 * tc * tc
                    px = 3.9 + 3.5 * tc
                    py = 2.4 + 2.2 * tc
                    vx, vy = 3.5, 2.2
                    ag = 0.35
                    tilt = 0.10 + 0.06 * tc
                    flutter_amp = max(25.0, 320.0 * math.exp(-tc * 0.7))
                    if vz <= 0.0:
                        st = 4
                        dep = 1
                        srv1 = int(params["srv.deploy_us"][0])
                else:  # descent on parachute
                    td = tf - 10.5
                    st = 5
                    tvc_x = tvc_y = 0.0
                    vz = -6.2
                    pz = max(0.0, 598.0 - 6.2 * td)
                    px = 33.0 + 1.8 * td
                    py = 20.0 + 1.2 * td
                    vx, vy = 1.8, 1.2
                    ag = 1.0
                    tilt = 0.25 * math.sin(td * 2.5)
                    flutter_amp = 18.0
                    if pz <= 0.05:
                        st, exp_rec = 6, 0
                max_h = max(max_h, pz)
            elif st == 6:
                px, py, pz = 180.0, 120.0, 0.0

            q = pad_quaternion(abs(tilt), az, now * 0.2)
            fl = FL_IMU | FL_BARO | FL_MAG | FL_GPS_FIX | FL_INS_FULL | FL_LORA | FL_FLASH | FL_EXP_OK
            if st in (2, 3, 4, 5):
                fl |= FL_LOGGING
            if exp_rec:
                fl |= FL_EXP_REC
            if dep:
                fl |= FL_CHUTE
            if tvc_en:
                fl |= FL_TVC_EN
            if tvc_act:
                fl |= FL_TVC_ACT
            lora_n += 1

            s_pkt = {
                "t": t_ms, "tf": tf_ms, "fw": 110, "st": st, "fl": fl,
                "p": [round(px, 2), round(py, 2), round(pz, 2)],
                "v": [round(vx, 2), round(vy, 2), round(vz, 2)],
                "a": [0.0, 0.0, round((ag - 1.0) * 9.81, 2)],
                "q": [round(v, 4) for v in q],
                "rpy": [round(math.degrees(tilt), 1), 0.0, 42.0],
                "maxh": round(max_h, 2), "ag": round(ag, 2),
                "bp": round(101325.0 * (1.0 - pz / 44330.0) ** 5.255, 1),
                "temp": 21.4, "hz": 200,
                "gps": [int((49.19506 + py / 111111.0) * 1e7), int((16.60684 + px / 72800.0) * 1e7),
                        round(230.0 + pz, 1), 11, 3, 0.9],
                "srv": [srv1, srv2, dep, 1000], "tvc": [tvc_x, tvc_y, tvc_act, tvc_en],
                "trh": 0 if st >= 3 else 1,
                "lora": [1, lora_n], "fs": [1, 48, 1024, 2, lora_n * 2],
            }
            self.line_rx.emit("S " + json.dumps(s_pkt))

            e_pkt = {
                "t": t_ms, "ok": 1, "fl": 0x15 | (0x08 if exp_rec else 0),
                "g": 5, "r": 6, "cm": 7, "hz": 540, "n": lora_n * 45, "kb": [128, 8192],
                "uv": [int(flutter_amp * math.sin(now * 28.0) + random.gauss(0, 6)),
                       int(0.8 * flutter_amp * math.cos(now * 28.0) + random.gauss(0, 6)),
                       int(0.4 * flutter_amp * math.sin(now * 19.0) + random.gauss(0, 5))],
                "rms": [int(flutter_amp * 0.7), int(flutter_amp * 0.55), int(flutter_amp * 0.3)],
                "pk": [int(max(flutter_amp, 420.0 if max_h > 50 else flutter_amp)),
                       int(max(flutter_amp * 0.8, 340.0 if max_h > 50 else flutter_amp * 0.8)), 140],
                "f": [86.4 if flutter_amp > 50 else 0.0, 86.1 if flutter_amp > 50 else 0.0, 0.0],
            }
            self.line_rx.emit("E " + json.dumps(e_pkt))

            if raw_on:
                r_pkt = {
                    "t": t_ms,
                    "acc": [0.01, -0.998, 0.02], "accr": [0.012, -1.003, 0.018],
                    "gyr": [random.gauss(0, 0.04), random.gauss(0, 0.04), random.gauss(0, 0.04)],
                    "mag": [21.5 + random.gauss(0, 0.2), -5.2, 43.1],
                    "p": 101325.0, "temp": 21.4, "goff": [0.012, -0.008, 0.004],
                }
                self.line_rx.emit("R " + json.dumps(r_pkt))

            time.sleep(0.1)


# ===========================================================================
#  Main Diagnostic Window
# ===========================================================================
class DaucusDiagWindow(QtWidgets.QMainWindow):
    def __init__(self, initial_port: str | None = None, demo: bool = False):
        super().__init__()
        self.setWindowTitle(APP_NAME)
        self.resize(1320, 860)

        self.worker = SerialWorker()
        self.worker.line_rx.connect(self._on_line)
        self.worker.status_changed.connect(self._on_conn_status)

        self.connected = False
        self.mode = "none"  # "fc" | "lora" | "exp"
        self.cur_state = 0
        self.last_s: dict = {}
        self.last_e: dict = {}
        self.params: dict[str, tuple[float, float, float, float]] = {}

        # Calibration buffers
        self._acc_buf: list[list[float]] | None = None
        self._acc_pts: list[list[float]] = []
        self._mag_on = False
        self._mag_pts: list[list[float]] = []
        self._pad_buf: list[tuple[float, float]] | None = None
        self._pad_t0 = 0.0

        # Log download buffers
        self._log_rows: list[dict] = []
        self._log_expect = 0
        self._exp_rows: list[dict] = []
        self._exp_dump_expect = 0
        self._exp_dump_got = 0
        self._t0_chart: float | None = None
        self._lora_csv_file = None
        self._lora_csv_writer = None

        root = QtWidgets.QWidget()
        self.setCentralWidget(root)
        vbox = QtWidgets.QVBoxLayout(root)
        vbox.setContentsMargins(0, 0, 0, 0)
        vbox.setSpacing(0)

        vbox.addWidget(self._build_header())

        self.tabs = QtWidgets.QTabWidget()
        self.tvc_tab = TvcSimTab(self)
        self.tabs.addTab(self._build_overview_tab(), "Přehled a let")
        self.tabs.addTab(self._build_servo_tab(), "Servo & TVC testy")
        self.tabs.addTab(self.tvc_tab, "TVC & PID Simulátor")
        self.tabs.addTab(self._build_exp_tab(), "Experiment (Flutter)")
        self.tabs.addTab(self._build_calib_tab(), "Kalibrace")
        self.tabs.addTab(self._build_log_tab(), "Letový záznam (Flash)")
        self.tabs.addTab(self._build_params_tab(), "Parametry")
        self.tabs.addTab(self._build_console_tab(), "Konzole")
        vbox.addWidget(self.tabs, 1)

        self._refresh_ports()
        if demo:
            self.worker.start_demo()
        elif initial_port:
            idx = self.port_cb.findText(initial_port)
            if idx >= 0:
                self.port_cb.setCurrentIndex(idx)
            else:
                self.port_cb.addItem(initial_port)
                self.port_cb.setCurrentText(initial_port)
            self._toggle_connect()

    # ------------------------------------------------------------------ header
    def _build_header(self) -> QtWidgets.QWidget:
        hdr = QtWidgets.QFrame()
        hdr.setObjectName("header")
        lay = QtWidgets.QVBoxLayout(hdr)
        lay.setContentsMargins(18, 10, 18, 10)
        lay.setSpacing(8)

        top = QtWidgets.QHBoxLayout()
        top.addWidget(label("DAUCUS", "wordAccent"))
        top.addWidget(label("· Avionika, TVC & Telemetrie", "title"))
        top.addSpacing(16)
        self.conn_lbl = label("Odpojeno", "muted")
        top.addWidget(self.conn_lbl)
        top.addStretch(1)

        self.port_cb = QtWidgets.QComboBox()
        self.port_cb.setMinimumWidth(140)
        top.addWidget(self.port_cb)
        b_ref = button("Obnovit")
        b_ref.clicked.connect(self._refresh_ports)
        top.addWidget(b_ref)
        self.conn_btn = button("Připojit", "primary")
        self.conn_btn.clicked.connect(self._toggle_connect)
        top.addWidget(self.conn_btn)
        b_demo = button("Demo simulace")
        b_demo.clicked.connect(lambda: self.worker.start_demo())
        top.addWidget(b_demo)
        lay.addLayout(top)

        chips = QtWidgets.QHBoxLayout()
        chips.setSpacing(8)
        self.c_state = chip("STAV: —")
        self.c_tvc   = chip("TVC: VYP")
        self.c_imu   = chip("IMU/BARO/MAG")
        self.c_gps   = chip("GPS: —")
        self.c_lora  = chip("LoRa: —")
        self.c_flash = chip("FLASH: —")
        self.c_exp   = chip("EXPERIMENT: nepřipojen")
        self.c_chute = chip("PADÁK: ZAJIŠTĚN")
        self.c_trh   = chip("TRH: —")
        for c in (self.c_state, self.c_tvc, self.c_imu, self.c_gps, self.c_lora,
                  self.c_flash, self.c_exp, self.c_chute, self.c_trh):
            chips.addWidget(c)
        chips.addStretch(1)
        lay.addLayout(chips)
        return hdr

    # ------------------------------------------------------------ Tab 1: Overview
    def _build_overview_tab(self) -> QtWidgets.QWidget:
        w = QtWidgets.QWidget()
        grid = QtWidgets.QGridLayout(w)
        grid.setContentsMargins(16, 14, 16, 14)
        grid.setSpacing(12)

        # Left column: 3D rocket + tilt + pad map
        c_att = Card("Orientace a poloha", "3-D model · Náklon · Rampa ENU")
        row_v = QtWidgets.QHBoxLayout()
        self.rocket_view = RocketView()
        row_v.addWidget(self.rocket_view, 2)
        col_r = QtWidgets.QVBoxLayout()
        self.tilt_bubble = TiltBubble()
        self.pad_map = PadMap()
        col_r.addWidget(self.tilt_bubble)
        col_r.addWidget(self.pad_map)
        row_v.addLayout(col_r, 1)
        c_att.lay.addLayout(row_v)
        grid.addWidget(c_att, 0, 0, 2, 1)

        # Top-right: Flight KPIs + control buttons
        c_kpi = Card("Letová data", "Kalmanův filtr + TriSenseINS + GPS LK76")
        kg = QtWidgets.QGridLayout()
        self.k_alt = label("0.0 m", "big")
        self.k_maxh = label("0.0 m", "big")
        self.k_vz = label("0.0 m/s", "big")
        self.k_ag = label("1.00 g", "big")
        self.k_gps = label("—", "value")
        self.k_baro = label("—", "value")
        self.k_lora = label("—", "value")
        self.k_st = label("—", "muted")

        kg.addWidget(label("Výška nad rampou", "subtle"), 0, 0)
        kg.addWidget(label("Apogeum (max)", "subtle"), 0, 1)
        kg.addWidget(label("Vert. rychlost vz", "subtle"), 0, 2)
        kg.addWidget(label("Zrychlení |a|", "subtle"), 0, 3)
        kg.addWidget(self.k_alt, 1, 0)
        kg.addWidget(self.k_maxh, 1, 1)
        kg.addWidget(self.k_vz, 1, 2)
        kg.addWidget(self.k_ag, 1, 3)

        kg.addWidget(label("GPS LK76:", "muted"), 2, 0)
        kg.addWidget(self.k_gps, 2, 1, 1, 3)
        kg.addWidget(label("Barometr:", "muted"), 3, 0)
        kg.addWidget(self.k_baro, 3, 1, 1, 3)
        kg.addWidget(label("LoRa / TVC:", "muted"), 4, 0)
        kg.addWidget(self.k_lora, 4, 1, 1, 3)
        c_kpi.lay.addLayout(kg)

        btns = QtWidgets.QHBoxLayout()
        b_arm = button("ZASTRČIT (ARM)", "primary", "Připraví raketu ke startu, zapne záznam do flash a experimentu")
        b_arm.clicked.connect(lambda: self._cmd("ARM"))
        b_dis = button("Odzastrčit (IDLE)", "danger")
        b_dis.clicked.connect(lambda: self._cmd("DISARM"))
        b_zero = button("Nulovat výšku", "", "Zachytí nový referenční tlak rampy")
        b_zero.clicked.connect(lambda: self._cmd("ZERO"))
        b_clr = button("Vyčistit grafy")
        b_clr.clicked.connect(self._clear_live_charts)
        self.b_rec_lora = button("Ukládat LoRa CSV", "", "Ukládá přijaté LoRa pakety do CSV souboru")
        self.b_rec_lora.clicked.connect(self._toggle_lora_csv)
        for b in (b_arm, b_dis, b_zero, b_clr, self.b_rec_lora):
            btns.addWidget(b)
        btns.addStretch(1)
        c_kpi.lay.addLayout(btns)
        grid.addWidget(c_kpi, 0, 1)

        # Bottom-right: Live strip charts
        c_ch = Card("Živé grafy", "Výška · Rychlost · Zrychlení")
        self.ch_alt = StripChart("Výška & vz", ["h [m]", "vz [m/s]"], "")
        self.ch_acc = StripChart("Zrychlení & flutter", ["|a| [g]", "flutter RMS/100 [µV]"], "")
        c_ch.lay.addWidget(self.ch_alt)
        c_ch.lay.addWidget(self.ch_acc)
        grid.addWidget(c_ch, 1, 1)

        grid.setColumnStretch(0, 5)
        grid.setColumnStretch(1, 6)
        return w

    # ------------------------------------------------------------ Tab 2: Servo & TVC Test
    def _build_servo_tab(self) -> QtWidgets.QWidget:
        w = QtWidgets.QWidget()
        lay = QtWidgets.QVBoxLayout(w)
        lay.setContentsMargins(16, 14, 16, 14)
        lay.setSpacing(12)

        c_mode = Card("Bezpečnostní TEST režim", "Ovládání serv a TVC vyžaduje aktivní TEST režim")
        r = QtWidgets.QHBoxLayout()
        self.b_test_on = button("Zapnout TEST režim", "primary")
        self.b_test_on.clicked.connect(lambda: self._cmd("TEST 1"))
        self.b_test_off = button("Ukončit TEST režim")
        self.b_test_off.clicked.connect(lambda: self._cmd("TEST 0"))
        b_tvc_on = button("Režim TVC ZAP", "", "Přepne Daucus na TVC raketu (GPIO9=TVC X, GPIO7=TVC Y, padák=GPIO28)")
        b_tvc_on.clicked.connect(lambda: (self._cmd("PARAM SET tvc.enable 1"), self._cmd("PARAM SAVE")))
        b_tvc_off = button("Klasická raketa (TVC VYP)", "", "Klasický režim bez TVC (GPIO9=padák)")
        b_tvc_off.clicked.connect(lambda: (self._cmd("PARAM SET tvc.enable 0"), self._cmd("PARAM SAVE")))
        self.srv_trh_lbl = label("Trhací pojistka (TRH / GPIO26): —", "value")
        for b in (self.b_test_on, self.b_test_off, b_tvc_on, b_tvc_off):
            r.addWidget(b)
        r.addSpacing(12)
        r.addWidget(self.srv_trh_lbl)
        r.addStretch(1)
        c_mode.lay.addLayout(r)
        lay.addWidget(c_mode)

        # TVC Gimbal Test Card
        c_tvc = Card("TVC Gimbal — Test a kalibrace neutrálu (GPIO9 = TVC X, GPIO7 = TVC Y)",
                     "Výchylka ve stupních · Kruhový test · Uložení trimů")
        rt1 = QtWidgets.QHBoxLayout()
        self.sl_tx = QtWidgets.QSlider(Qt.Orientation.Horizontal)
        self.sl_tx.setRange(-150, 150)  # 0.1 deg steps -> -15..+15 deg
        self.sl_tx.setValue(0)
        self.lbl_tx = label("0.0°", "value")
        self.sl_tx.valueChanged.connect(lambda v: self.lbl_tx.setText(f"{v*0.1:+.1f}°"))
        self.sl_tx.sliderReleased.connect(lambda: self._cmd(f"TVC {self.sl_tx.value()*0.1:.1f} {self.sl_ty.value()*0.1:.1f}"))

        self.sl_ty = QtWidgets.QSlider(Qt.Orientation.Horizontal)
        self.sl_ty.setRange(-150, 150)
        self.sl_ty.setValue(0)
        self.lbl_ty = label("0.0°", "value")
        self.sl_ty.valueChanged.connect(lambda v: self.lbl_ty.setText(f"{v*0.1:+.1f}°"))
        self.sl_ty.sliderReleased.connect(lambda: self._cmd(f"TVC {self.sl_tx.value()*0.1:.1f} {self.sl_ty.value()*0.1:.1f}"))

        rt1.addWidget(label("TVC X:", "muted"))
        rt1.addWidget(self.sl_tx, 1)
        rt1.addWidget(self.lbl_tx)
        rt1.addSpacing(16)
        rt1.addWidget(label("TVC Y:", "muted"))
        rt1.addWidget(self.sl_ty, 1)
        rt1.addWidget(self.lbl_ty)
        c_tvc.lay.addLayout(rt1)

        rt2 = QtWidgets.QHBoxLayout()
        for txt, fn, kind in (
            ("Vycentrovat (0°, 0°)", self._tvc_center_btn, ""),
            ("Kruhový test TVC (2.5 s)", lambda: self._cmd("TVC CIRCLE"), "primary"),
            ("Uložit S1 jako X trim", self._save_tvc_x_trim, ""),
            ("Uložit S2 jako Y trim", self._save_tvc_y_trim, ""),
        ):
            b = button(txt, kind)
            b.clicked.connect(fn)
            rt2.addWidget(b)
        rt2.addStretch(1)
        c_tvc.lay.addLayout(rt2)
        lay.addWidget(c_tvc)

        # Servo 1 (Primary Parachute / TVC X raw us)
        c_s1 = Card("Servo 1 (GPIO9) & Padák", "Přímý pulz µs · Nastavení polohy ZAJIŠTĚNO / VYPUŠTĚNO")
        r1 = QtWidgets.QHBoxLayout()
        self.sl_s1 = QtWidgets.QSlider(Qt.Orientation.Horizontal)
        self.sl_s1.setRange(500, 2500)
        self.sl_s1.setValue(1000)
        self.lbl_s1 = label("1000 µs", "value")
        self.sl_s1.valueChanged.connect(lambda v: self.lbl_s1.setText(f"{v} µs"))
        self.sl_s1.sliderReleased.connect(lambda: self._cmd(f"SERVO 1 {self.sl_s1.value()}"))
        r1.addWidget(label("Pulz S1:", "muted"))
        r1.addWidget(self.sl_s1, 1)
        r1.addWidget(self.lbl_s1)
        c_s1.lay.addLayout(r1)

        r1b = QtWidgets.QHBoxLayout()
        for txt, fn, kind in (
            ("ZAJIŠTĚNO (LOCK)", lambda: self._cmd("SERVO LOCK"), ""),
            ("VYPUSTIT PADÁK (DEPLOY)", lambda: self._cmd("SERVO DEPLOY"), "danger"),
            ("Uložit polohu jako LOCK", self._save_servo_lock, "primary"),
            ("Uložit polohu jako DEPLOY", self._save_servo_deploy, "primary"),
        ):
            b = button(txt, kind)
            b.clicked.connect(fn)
            r1b.addWidget(b)
        r1b.addStretch(1)
        c_s1.lay.addLayout(r1b)
        lay.addWidget(c_s1)

        # Servo 2 + Buzzer + RGB
        c_s2 = Card("Servo 2 (GPIO7) · Bzučák (GPIO27) · RGB LED (GPIO28)", "Kontrola zbývajících periferií")
        r2 = QtWidgets.QHBoxLayout()
        self.sl_s2 = QtWidgets.QSlider(Qt.Orientation.Horizontal)
        self.sl_s2.setRange(500, 2500)
        self.sl_s2.setValue(1500)
        self.lbl_s2 = label("1500 µs", "value")
        self.sl_s2.valueChanged.connect(lambda v: self.lbl_s2.setText(f"{v} µs"))
        self.sl_s2.sliderReleased.connect(lambda: self._cmd(f"SERVO 2 {self.sl_s2.value()}"))
        r2.addWidget(label("Pulz S2:", "muted"))
        r2.addWidget(self.sl_s2, 1)
        r2.addWidget(self.lbl_s2)
        c_s2.lay.addLayout(r2)

        r3 = QtWidgets.QHBoxLayout()
        b_bz = button("Pípnout bzučák (4 kHz)")
        b_bz.clicked.connect(lambda: self._cmd("BUZZ"))
        b_r = button("RGB Červená")
        b_r.clicked.connect(lambda: self._cmd("RGB 80 0 0"))
        b_g = button("RGB Zelená")
        b_g.clicked.connect(lambda: self._cmd("RGB 0 80 0"))
        b_b = button("RGB Modrá")
        b_b.clicked.connect(lambda: self._cmd("RGB 0 0 80"))
        for b in (b_bz, b_r, b_g, b_b):
            r3.addWidget(b)
        r3.addStretch(1)
        c_s2.lay.addLayout(r3)
        lay.addWidget(c_s2)
        lay.addStretch(1)
        return w

    # ------------------------------------------------------------ Tab 3: Flutter Experiment
    def _build_exp_tab(self) -> QtWidgets.QWidget:
        w = QtWidgets.QWidget()
        lay = QtWidgets.QVBoxLayout(w)
        lay.setContentsMargins(16, 14, 16, 14)
        lay.setSpacing(12)

        c_top = Card("Experimentální deska — Flutter křidélek (2× ADS1220 + W25Q64 8 MB)",
                     "Ovládání přes I2C (0x42 z Daucusu) nebo přímo přes USB")
        self.exp_info = label("Experimentální deska nepřipojena (I2C 0x42 neodpovídá).", "muted")
        c_top.lay.addWidget(self.exp_info)

        r = QtWidgets.QHBoxLayout()
        for txt, cmd, kind in (
            ("Tárovat tenzometry (TARE)", "TARE", ""),
            ("Spustit záznam (START)", "START", "primary"),
            ("Zastavit záznam (STOP)", "STOP", ""),
            ("Smazat W25Q64 flash", "ERASE", "danger"),
        ):
            b = button(txt, kind)
            b.clicked.connect(lambda _=False, c=cmd: self._exp_cmd(c))
            r.addWidget(b)
        r.addSpacing(12)
        r.addWidget(label("Zesílení:", "muted"))
        self.exp_gain_cb = QtWidgets.QComboBox()
        self.exp_gain_cb.addItems(GAIN_LABELS)
        self.exp_gain_cb.setCurrentIndex(5)
        r.addWidget(self.exp_gain_cb)
        r.addWidget(label("Rychlost:", "muted"))
        self.exp_rate_cb = QtWidgets.QComboBox()
        self.exp_rate_cb.addItems(RATE_LABELS)
        self.exp_rate_cb.setCurrentIndex(6)
        r.addWidget(self.exp_rate_cb)
        b_cfg = button("Nastavit ADC")
        b_cfg.clicked.connect(self._exp_apply_cfg)
        r.addWidget(b_cfg)
        r.addStretch(1)
        c_top.lay.addLayout(r)

        # Per-channel readout
        cg = QtWidgets.QGridLayout()
        self.exp_ch_lbls = []
        for i in range(3):
            cg.addWidget(label(f"Kanál {i + 1} (D{i + 1} / AN{i + 1})", "subtle"), 0, i)
            lbl = label("— µV | RMS — | Peak — | — Hz", "value")
            cg.addWidget(lbl, 1, i)
            self.exp_ch_lbls.append(lbl)
        c_top.lay.addLayout(cg)
        lay.addWidget(c_top)

        self.ch_exp = StripChart("Tenzometry (diferenciální napětí)", ["CH1", "CH2", "CH3"], "µV", maxlen=300)
        self.ch_exp.setMinimumHeight(210)
        lay.addWidget(self.ch_exp, 1)

        c_dl = Card("Přímé stažení vysokorychlostních dat (USB připojení přímo do Experiment desky)",
                    "8 MB W25Q64 · 24-bajtové záznamy (~500 Hz/kanál)")
        rdl = QtWidgets.QHBoxLayout()
        b_dl = button("Stáhnout W25Q64 záznam (USB)", "primary")
        b_dl.clicked.connect(self._exp_dump_start)
        b_csv = button("Exportovat flutter CSV…")
        b_csv.clicked.connect(self._exp_export_csv)
        self.exp_prog = QtWidgets.QProgressBar()
        self.exp_prog.setFormat("%v / %m stránek")
        rdl.addWidget(b_dl)
        rdl.addWidget(b_csv)
        rdl.addWidget(self.exp_prog, 1)
        c_dl.lay.addLayout(rdl)
        lay.addWidget(c_dl)
        return w

    # ------------------------------------------------------------ Tab 4: Calibration
    def _build_calib_tab(self) -> QtWidgets.QWidget:
        w = QtWidgets.QWidget()
        g = QtWidgets.QGridLayout(w)
        g.setContentsMargins(16, 14, 16, 14)
        g.setSpacing(12)

        # Gyro
        c_g = Card("Gyroskop", "Nulová odchylka v klidu (1 s)")
        c_g.lay.addWidget(label("Nechte raketu 2 s v úplném klidu a klikněte na Kalibrovat.", "muted"))
        rg = QtWidgets.QHBoxLayout()
        b_g = button("Kalibrovat gyro", "primary")
        b_g.clicked.connect(lambda: self._cmd("CAL GYRO"))
        self.cal_g_lbl = label("|ω| = —", "value")
        rg.addWidget(b_g)
        rg.addWidget(self.cal_g_lbl)
        rg.addStretch(1)
        c_g.lay.addLayout(rg)
        g.addWidget(c_g, 0, 0)

        # Pad GPS
        c_p = Card("Poloha rampy (GPS LK76)", "10 s průměr -> nav.pad_lat_deg / nav.pad_lon_deg")
        rp = QtWidgets.QHBoxLayout()
        b_p = button("Rampa = tady (10 s)", "primary")
        b_p.clicked.connect(self._pad_cal_start)
        b_pc = button("Zrušit pevnou rampu")
        b_pc.clicked.connect(self._pad_cal_clear)
        self.cal_p_lbl = label("—", "muted")
        rp.addWidget(b_p)
        rp.addWidget(b_pc)
        rp.addWidget(self.cal_p_lbl, 1)
        c_p.lay.addLayout(rp)
        g.addWidget(c_p, 0, 1)

        # Accel 6-pos
        c_a = Card("Akcelerometr", "Aspoň 6 různých poloh v klidu (elipsoid)")
        ra = QtWidgets.QHBoxLayout()
        b_ac = button("Zachytit polohu (2 s)", "primary")
        b_ac.clicked.connect(self._acc_capture)
        b_af = button("Spočítat & uložit")
        b_af.clicked.connect(self._acc_fit_save)
        b_ar = button("Vymazat")
        b_ar.clicked.connect(self._acc_reset)
        for b in (b_ac, b_af, b_ar):
            ra.addWidget(b)
        ra.addStretch(1)
        c_a.lay.addLayout(ra)
        self.cal_a_lbl = label("Zachyceno poloh: 0 / 6", "muted")
        c_a.lay.addWidget(self.cal_a_lbl)
        g.addWidget(c_a, 1, 0)

        # Mag 3D sphere
        c_m = Card("Magnetometr", "Pomalé otáčení do všech směrů (hard + soft iron)")
        rm = QtWidgets.QHBoxLayout()
        self.b_mag_rec = button("Spustit sběr mag", "primary")
        self.b_mag_rec.clicked.connect(self._mag_toggle)
        b_mf = button("Spočítat & uložit")
        b_mf.clicked.connect(self._mag_fit_save)
        b_mr = button("Vymazat")
        b_mr.clicked.connect(self._mag_reset)
        for b in (self.b_mag_rec, b_mf, b_mr):
            rm.addWidget(b)
        rm.addStretch(1)
        c_m.lay.addLayout(rm)
        self.cal_m_lbl = label("Vzorků: 0 | Pokrytí koule: 0 %", "muted")
        c_m.lay.addWidget(self.cal_m_lbl)
        g.addWidget(c_m, 1, 1)

        g.setRowStretch(2, 1)
        return w

    # ------------------------------------------------------------ Tab 5: Flight Log
    def _build_log_tab(self) -> QtWidgets.QWidget:
        w = QtWidgets.QWidget()
        lay = QtWidgets.QVBoxLayout(w)
        lay.setContentsMargins(16, 14, 16, 14)
        lay.setSpacing(12)

        c = Card("Interní flash XIAO RP2350 (LittleFS)", "50 Hz letové záznamy (72 B / záznam)")
        r = QtWidgets.QHBoxLayout()
        for txt, fn, kind in (
            ("Načíst seznam letů", lambda: self._cmd("LOG LIST"), ""),
            ("Stáhnout vybraný let", self._log_download_selected, "primary"),
            ("Exportovat CSV…", self._log_export_csv, ""),
            ("Otevřít CSV…", self._log_open_csv, ""),
            ("Smazat lety ve flash…", self._log_erase, "danger"),
        ):
            b = button(txt, kind)
            b.clicked.connect(fn)
            r.addWidget(b)
        r.addStretch(1)
        c.lay.addLayout(r)

        self.log_info_lbl = label("Obsah neznámý — klikněte na Načíst seznam letů.", "muted")
        c.lay.addWidget(self.log_info_lbl)

        self.log_tab = QtWidgets.QTableWidget(0, 3)
        self.log_tab.setHorizontalHeaderLabels(["Soubor", "Velikost [B]", "Záznamů"])
        self.log_tab.verticalHeader().setVisible(False)
        self.log_tab.horizontalHeader().setStretchLastSection(True)
        self.log_tab.setSelectionBehavior(QtWidgets.QAbstractItemView.SelectionBehavior.SelectRows)
        self.log_tab.setMaximumHeight(150)
        c.lay.addWidget(self.log_tab)

        self.log_prog = QtWidgets.QProgressBar()
        self.log_prog.setFormat("%v / %m záznamů")
        c.lay.addWidget(self.log_prog)
        lay.addWidget(c)

        pg = QtWidgets.QGridLayout()
        self.lc_alt = StripChart("Let: Výška", ["h [m]"], "m", maxlen=5000)
        self.lc_vel = StripChart("Let: Rychlost", ["vz", "vx", "vy"], "m/s", maxlen=5000)
        self.lc_acc = StripChart("Let: Zrychlení", ["az", "ax", "ay"], "m/s²", maxlen=5000)
        self.lc_exp = StripChart("Let: TVC & Flutter", ["TVC X [°]", "TVC Y [°]", "Flutter/100"], "", maxlen=5000)
        pg.addWidget(self.lc_alt, 0, 0)
        pg.addWidget(self.lc_vel, 0, 1)
        pg.addWidget(self.lc_acc, 1, 0)
        pg.addWidget(self.lc_exp, 1, 1)
        lay.addLayout(pg, 1)
        return w

    # ------------------------------------------------------------ Tab 6: Params
    def _build_params_tab(self) -> QtWidgets.QWidget:
        w = QtWidgets.QWidget()
        lay = QtWidgets.QVBoxLayout(w)
        lay.setContentsMargins(16, 14, 16, 14)
        lay.setSpacing(10)

        r = QtWidgets.QHBoxLayout()
        for txt, fn, kind in (
            ("Načíst z rakety", lambda: self._cmd("PARAM LIST"), ""),
            ("Odeslat změny", self._params_send_all, "primary"),
            ("Uložit do flash (PARAM SAVE)", lambda: self._cmd("PARAM SAVE"), "primary"),
            ("Obnovit výchozí", self._params_reset_defaults, "danger"),
        ):
            b = button(txt, kind)
            b.clicked.connect(fn)
            r.addWidget(b)
        r.addStretch(1)
        lay.addLayout(r)

        self.prm_tab = QtWidgets.QTableWidget(0, 5)
        self.prm_tab.setHorizontalHeaderLabels(["Klíč", "Hodnota", "Výchozí", "Rozsah", "Popis"])
        self.prm_tab.verticalHeader().setVisible(False)
        self.prm_tab.horizontalHeader().setStretchLastSection(True)
        self.prm_tab.setAlternatingRowColors(True)
        lay.addWidget(self.prm_tab, 1)
        return w

    # ------------------------------------------------------------ Tab 7: Console
    def _build_console_tab(self) -> QtWidgets.QWidget:
        w = QtWidgets.QWidget()
        lay = QtWidgets.QVBoxLayout(w)
        lay.setContentsMargins(16, 14, 16, 14)
        lay.setSpacing(8)
        self.console = QtWidgets.QPlainTextEdit()
        self.console.setReadOnly(True)
        self.console.setMaximumBlockCount(1500)
        lay.addWidget(self.console, 1)

        r = QtWidgets.QHBoxLayout()
        self.cmd_edit = QtWidgets.QLineEdit()
        self.cmd_edit.setPlaceholderText("Zadejte příkaz (např. PING, ARM, DISARM, TEST 1, LOG LIST, PARAM LIST)…")
        self.cmd_edit.returnPressed.connect(self._send_console_cmd)
        b = button("Odeslat", "primary")
        b.clicked.connect(self._send_console_cmd)
        r.addWidget(self.cmd_edit, 1)
        r.addWidget(b)
        lay.addLayout(r)
        return w

    # --------------------------------------------------------- Connection & commands
    def _refresh_ports(self):
        self.port_cb.clear()
        if serial is None:
            self.port_cb.addItem("(chybí pyserial)")
            return
        for p in serial.tools.list_ports.comports():
            self.port_cb.addItem(f"{p.device} — {p.description}", p.device)
        if self.port_cb.count() == 0:
            self.port_cb.addItem("(žádný port)", "")

    def _toggle_connect(self):
        if self.connected:
            self.worker.stop()
            return
        port = self.port_cb.currentData() or self.port_cb.currentText().split(" ")[0]
        if not port or port.startswith("("):
            return
        self.worker.start_serial(port)

    def _on_conn_status(self, ok: bool, msg: str):
        self.connected = ok
        self.conn_lbl.setText(msg)
        self.conn_btn.setText("Odpojit" if ok else "Připojit")

    def _cmd(self, text: str):
        if not self.connected:
            return
        self.console.appendPlainText(f">>> {text}")
        self.worker.send(text)

    def _send_console_cmd(self):
        t = self.cmd_edit.text().strip()
        if t:
            self._cmd(t)
            self.cmd_edit.clear()

    def _exp_cmd(self, sub: str):
        # Forward through Daucus I2C bridge if connected to FC, or directly if USB on Experiment board
        if self.mode == "exp":
            self._cmd(sub)
        else:
            self._cmd(f"EXP {sub}")

    def _exp_apply_cfg(self):
        g = self.exp_gain_cb.currentIndex()
        r = self.exp_rate_cb.currentIndex()
        if self.mode == "exp":
            self._cmd(f"CFG {g} {r} 7")
        else:
            self._cmd(f"EXP CFG {g} {r | (7 << 4)}")

    def _save_servo_lock(self):
        v = self.sl_s1.value()
        self._cmd(f"PARAM SET srv.lock_us {v}")
        self._cmd("PARAM SAVE")

    def _save_servo_deploy(self):
        v = self.sl_s1.value()
        self._cmd(f"PARAM SET srv.deploy_us {v}")
        self._cmd("PARAM SAVE")

    def _tvc_center_btn(self):
        self.sl_tx.setValue(0)
        self.sl_ty.setValue(0)
        self._cmd("TVC CENTER")

    def _save_tvc_x_trim(self):
        self._cmd(f"PARAM SET tvc.x_trim_us {self.sl_s1.value()}")
        self._cmd("PARAM SAVE")

    def _save_tvc_y_trim(self):
        self._cmd(f"PARAM SET tvc.y_trim_us {self.sl_s2.value()}")
        self._cmd("PARAM SAVE")

    def _clear_live_charts(self):
        self._t0_chart = None
        self.ch_alt.clear()
        self.ch_acc.clear()
        self.ch_exp.clear()
        self.pad_map.clear()

    def _toggle_lora_csv(self):
        if self._lora_csv_file is not None:
            self._lora_csv_file.close()
            self._lora_csv_file = None
            self._lora_csv_writer = None
            self.b_rec_lora.setText("Ukládat LoRa CSV")
            return
        path, _ = QtWidgets.QFileDialog.getSaveFileName(self, "Uložit LoRa telemetrii", "daucus_lora.csv", "CSV (*.csv)")
        if not path:
            return
        self._lora_csv_file = open(path, "w", newline="", encoding="utf-8")
        self._lora_csv_writer = csv.writer(self._lora_csv_file)
        self._lora_csv_writer.writerow(
            ["seq", "t_ms", "state", "flags", "px", "py", "pz", "max_alt", "vx", "vy", "vz",
             "accel_g", "pressure_pa", "temp_c", "lat_deg", "lon_deg", "sats", "hdop",
             "tvc_x_deg", "tvc_y_deg", "exp_rms_uv", "exp_freq_hz", "rssi", "snr"]
        )
        self.b_rec_lora.setText("Zastavit LoRa CSV")

    # --------------------------------------------------------- Incoming line router
    def _on_line(self, line: str):
        if line.startswith("OK PONG "):
            if "Experiment_Flutter" in line:
                self.mode = "exp"
                self.tabs.setCurrentIndex(3)
            elif "Ground_Receiver" in line:
                self.mode = "lora"
            else:
                self.mode = "fc"
            self.console.appendPlainText(line)
            return

        if line.startswith("S "):
            self.mode = "fc"
            try:
                self._handle_state(json.loads(line[2:]))
            except Exception:
                pass
            return

        if line.startswith("L "):
            self.mode = "lora"
            try:
                self._handle_lora(json.loads(line[2:]))
            except Exception:
                pass
            return

        if line.startswith("E "):
            try:
                self._handle_exp(json.loads(line[2:]))
            except Exception:
                pass
            return

        if line.startswith("R "):
            try:
                self._handle_raw(json.loads(line[2:]))
            except Exception:
                pass
            return

        if line.startswith("P "):
            self._handle_param_line(line)
            return

        if line.startswith(("LOGINFO ", "LOGFILE ", "LOGLIST ", "LOGBEGIN ", "LOGEND ", "D ")):
            self._handle_log_line(line)
            return

        if line.startswith(("EXPDUMP ", "X ")):
            self._handle_exp_dump_line(line)
            return

        self.console.appendPlainText(line)

    # --------------------------------------------------------- Telemetry handlers
    def _handle_state(self, d: dict):
        self.last_s = d
        st = int(d.get("st", 0))
        fl = int(d.get("fl", 0))
        self.cur_state = st

        st_chip = "ok" if st in (1, 6) else ("warn" if st in (2, 7) else ("bad" if st == 8 else "hot"))
        set_chip(self.c_state, f"STAV: {STATE_NAMES.get(st, st)}", st_chip)
        tvc = d.get("tvc", [0.0, 0.0, 0, 0])
        tvc_x, tvc_y, tvc_act, tvc_en = float(tvc[0]), float(tvc[1]), bool(tvc[2]), bool(tvc[3])
        if tvc_act:
            set_chip(self.c_tvc, f"TVC AKTIVNÍ {tvc_x:+.1f}°/{tvc_y:+.1f}°", "hot")
        elif tvc_en:
            set_chip(self.c_tvc, f"TVC PŘIPRAVENO", "ok")
        else:
            set_chip(self.c_tvc, "TVC: VYP", "")
        set_chip(self.c_imu, "IMU/BARO/MAG", "ok" if (fl & (FL_IMU | FL_BARO)) == (FL_IMU | FL_BARO) else "bad")

        gps = d.get("gps", [0, 0, 0, 0, 0, 99])
        lat, lon, msl, sats, fix, hdop = gps[0] * 1e-7, gps[1] * 1e-7, gps[2], gps[3], gps[4], gps[5]
        set_chip(self.c_gps, f"GPS: {sats} sat ({'3D' if fix >= 3 else ('2D' if fix == 2 else 'NO')})",
                 "ok" if fix >= 3 else ("warn" if fix == 2 else "bad"))

        lora = d.get("lora", [0, 0])
        set_chip(self.c_lora, f"LoRa: {'TX ' + str(lora[1]) if lora[0] else 'FAIL'}", "ok" if lora[0] else "bad")

        fs = d.get("fs", [0, 0, 0, 0, 0])
        set_chip(self.c_flash, f"FLASH: {fs[1]}/{fs[2]} kB" if fs[0] else "FLASH: bez FS",
                 "warn" if (fl & FL_LOGGING) else ("ok" if fs[0] else "bad"))

        set_chip(self.c_exp,
                 "EXP: ZÁZNAM" if (fl & FL_EXP_REC) else ("EXP: OK (I2C)" if (fl & FL_EXP_OK) else "EXP: nepřipojen"),
                 "warn" if (fl & FL_EXP_REC) else ("ok" if (fl & FL_EXP_OK) else ""))

        srv = d.get("srv", [1000, 1000, 0])
        dep = bool(srv[2])
        set_chip(self.c_chute, "PADÁK: VYPUŠTĚN" if dep else "PADÁK: ZAJIŠTĚN", "hot" if dep else "ok")

        trh = int(d.get("trh", 0))
        set_chip(self.c_trh, "TRH: ZASUNUTO" if trh else "TRH: VYTAŽENO", "ok" if trh else "warn")
        self.srv_trh_lbl.setText(f"Trhací pojistka (GPIO26): {'ZASUNUTO (HIGH)' if trh else 'VYTAŽENO (LOW)'}")

        px, py, pz = d.get("p", [0, 0, 0])
        vx, vy, vz = d.get("v", [0, 0, 0])
        q = d.get("q", [1, 0, 0, 0])
        ag = float(d.get("ag", 1.0))

        self.rocket_view.set_state(q, valid=bool(fl & FL_IMU), deployed=dep,
                                   tvc=(tvc_x, tvc_y), tvc_active=tvc_act)
        att = attitude_summary(*q)
        self.tilt_bubble.set_tilt(att["tilt"], att["tilt_az"])
        self.pad_map.push(px, py)

        self.k_alt.setText(f"{pz:.1f} m")
        self.k_maxh.setText(f"{d.get('maxh', 0.0):.1f} m")
        self.k_vz.setText(f"{vz:+.1f} m/s")
        self.k_ag.setText(f"{ag:.2f} g")
        self.k_gps.setText(f"{lat:.6f}°, {lon:.6f}°  |  MSL {msl:.1f} m  |  HDOP {hdop:.1f}  |  E {px:+.1f} N {py:+.1f} m")
        self.k_baro.setText(f"{d.get('bp', 0.0):.1f} Pa  |  {d.get('temp', 0.0):.1f} °C  |  INS {d.get('hz', 0):.0f} Hz")
        tvc_txt = f"TVC {tvc_x:+.1f}°/{tvc_y:+.1f}°" if tvc_en else f"Servo {srv[0]} µs"
        self.k_lora.setText(f"TX {lora[1]} paketů  |  {STATE_CZ.get(st, '')}  |  {tvc_txt}")

        # Live charts
        t = d.get("t", 0) * 1e-3
        if self._t0_chart is None:
            self._t0_chart = t
        tr = t - self._t0_chart
        rms0 = (self.last_e.get("rms", [0])[0] / 100.0) if self.last_e.get("ok") else 0.0
        self.ch_alt.push(tr, [pz, vz])
        self.ch_acc.push(tr, [ag, rms0])

        # Pad GPS averaging
        if self._pad_buf is not None and fix >= 3:
            self._pad_buf.append((lat, lon))
            rem = max(0.0, 10.0 - (time.monotonic() - self._pad_t0))
            self.cal_p_lbl.setText(f"Průměruji GPS ({len(self._pad_buf)} vzorků, zbývá {rem:.1f} s)…")
            if rem <= 0.0:
                mlat = sum(x[0] for x in self._pad_buf) / len(self._pad_buf)
                mlon = sum(x[1] for x in self._pad_buf) / len(self._pad_buf)
                self._pad_buf = None
                self._cmd(f"PARAM SET nav.pad_lat_deg {mlat:.7f}")
                self._cmd(f"PARAM SET nav.pad_lon_deg {mlon:.7f}")
                self._cmd("PARAM SAVE")
                self.cal_p_lbl.setText(f"Uloženo: {mlat:.6f}°, {mlon:.6f}°")

    def _handle_lora(self, d: dict):
        st = int(d.get("st", 0))
        fl = int(d.get("fl", 0))
        px, py, pz = d.get("p", [0, 0, 0])
        vx, vy, vz = d.get("v", [0, 0, 0])
        q = d.get("q", [1, 0, 0, 0])
        ag = float(d.get("ag", 1.0))
        gps = d.get("gps", [0, 0, 0, 99])
        lat, lon, sats, hdop = gps[0] * 1e-7, gps[1] * 1e-7, gps[2], gps[3]
        tvc = d.get("tvc", [0.0, 0.0])
        tvc_x, tvc_y = float(tvc[0]), float(tvc[1])
        tvc_en = bool(fl & FL_TVC_EN)
        tvc_act = bool(fl & FL_TVC_ACT)
        exp = d.get("exp", [0, 0, 0.0])
        dep = bool(fl & FL_CHUTE)

        set_chip(self.c_state, f"LORA: {STATE_NAMES.get(st, st)}", "hot" if st in (3, 4) else "ok")
        if tvc_act:
            set_chip(self.c_tvc, f"TVC {tvc_x:+.1f}°/{tvc_y:+.1f}°", "hot")
        elif tvc_en:
            set_chip(self.c_tvc, "TVC PŘIPRAVENO", "ok")
        else:
            set_chip(self.c_tvc, "TVC: VYP", "")
        set_chip(self.c_lora, f"RSSI {d.get('rssi', 0)} dBm · SNR {d.get('snr', 0):.1f}", "ok")
        set_chip(self.c_gps, f"GPS: {sats} sat", "ok" if sats >= 4 else "warn")
        set_chip(self.c_chute, "PADÁK: VYPUŠTĚN" if dep else "PADÁK: ZAJIŠTĚN", "hot" if dep else "ok")
        set_chip(self.c_exp, f"FLUTTER: {exp[1]} µV @ {exp[2]:.1f} Hz" if exp[0] else "EXP: —",
                 "warn" if exp[1] > 150 else ("ok" if exp[0] else ""))

        self.rocket_view.set_state(q, valid=True, deployed=dep,
                                   tvc=(tvc_x, tvc_y), tvc_active=tvc_act)
        att = attitude_summary(*q)
        self.tilt_bubble.set_tilt(att["tilt"], att["tilt_az"])
        self.pad_map.push(px, py)

        self.k_alt.setText(f"{pz:.1f} m")
        self.k_maxh.setText(f"{d.get('maxh', 0.0):.1f} m")
        self.k_vz.setText(f"{vz:+.1f} m/s")
        self.k_ag.setText(f"{ag:.2f} g")
        self.k_gps.setText(f"{lat:.6f}°, {lon:.6f}°  |  {sats} sat  |  HDOP {hdop:.1f}  |  E {px:+.1f} N {py:+.1f} m")
        self.k_baro.setText(f"{d.get('bp', 0)} Pa  |  {d.get('temp', 0.0):.1f} °C")
        rx = d.get("rx", [0, 0])
        self.k_lora.setText(f"LoRa RX #{d.get('seq', 0)} (OK {rx[0]}, bad {rx[1]})  |  RSSI {d.get('rssi', 0)} dBm")

        t = d.get("t", 0) * 1e-3
        if self._t0_chart is None:
            self._t0_chart = t
        self.ch_alt.push(t - self._t0_chart, [pz, vz])
        self.ch_acc.push(t - self._t0_chart, [ag, exp[1] / 100.0])

        if self._lora_csv_writer is not None:
            self._lora_csv_writer.writerow([
                d.get("seq", 0), d.get("t", 0), st, fl, px, py, pz, d.get("maxh", 0),
                vx, vy, vz, ag, d.get("bp", 0), d.get("temp", 0),
                f"{lat:.7f}", f"{lon:.7f}", sats, hdop, tvc_x, tvc_y, exp[1], exp[2], d.get("rssi", 0), d.get("snr", 0),
            ])
            self._lora_csv_file.flush()

    def _handle_exp(self, d: dict):
        self.last_e = d
        if not d.get("ok"):
            self.exp_info.setText("Experimentální deska nepřipojena (I2C 0x42 neodpovídá).")
            return
        fl = int(d.get("fl", 0))
        kb = d.get("kb", [0, 8192])
        rec_txt = "ZÁZNAM BĚŽÍ" if (fl & 0x08) else ("MAŽE FLASH…" if (fl & 0x40) else "připraveno")
        g_idx = min(7, int(d.get("g", 5)))
        r_idx = min(6, int(d.get("r", 6)))
        self.exp_info.setText(
            f"Stav: {rec_txt}  |  ADC1={'OK' if fl & 1 else 'ERR'} ADC2={'OK' if fl & 2 else '—'}  "
            f"W25Q64={'OK' if fl & 4 else 'ERR'} ({kb[0]}/{kb[1]} kB, {d.get('n', 0)} vzorků)  |  "
            f"{d.get('hz', 0)} Hz/kanál  |  Gain {GAIN_LABELS[g_idx]} · {RATE_LABELS[r_idx]}"
        )
        uv = d.get("uv", [0, 0, 0])
        rms = d.get("rms", [0, 0, 0])
        pk = d.get("pk", [0, 0, 0])
        fq = d.get("f", [0.0, 0.0, 0.0])
        for i in range(3):
            self.exp_ch_lbls[i].setText(
                f"{uv[i]:+d} µV  |  RMS {rms[i]} µV  |  Peak {pk[i]} µV  |  {fq[i]:.1f} Hz"
            )
        t = d.get("t", 0) * 1e-3
        if self._t0_chart is None:
            self._t0_chart = t
        self.ch_exp.push(t - self._t0_chart, uv)

    # --------------------------------------------------------- Calibration handlers
    def _handle_raw(self, d: dict):
        gyr = d.get("gyr", [0, 0, 0])
        wmag = math.sqrt(sum(v * v for v in gyr))
        goff = d.get("goff", [0, 0, 0])
        self.cal_g_lbl.setText(f"|ω| = {wmag:.3f} °/s  (offset [{goff[0]:.2f}, {goff[1]:.2f}, {goff[2]:.2f}])")

        if self._acc_buf is not None:
            self._acc_buf.append(d.get("accr", d.get("acc", [0, 0, 0])))
            if len(self._acc_buf) >= 35:
                avg = [sum(x[i] for x in self._acc_buf) / len(self._acc_buf) for i in range(3)]
                self._acc_pts.append(avg)
                self._acc_buf = None
                self.cal_a_lbl.setText(
                    f"Zachyceno poloh: {len(self._acc_pts)} / 6  (poslední: {avg[0]:+.3f}, {avg[1]:+.3f}, {avg[2]:+.3f} g)"
                )
                if not self._mag_on:
                    self._cmd("RAW 0")

        if self._mag_on:
            m = d.get("mag", [0, 0, 0])
            if not self._mag_pts or math.dist(m, self._mag_pts[-1]) > 0.4:
                self._mag_pts.append(m)
            cov = sphere_coverage(self._mag_pts) * 100.0 if (sphere_coverage and len(self._mag_pts) >= 15) else 0.0
            self.cal_m_lbl.setText(f"Vzorků: {len(self._mag_pts)}  |  Pokrytí koule: {cov:.0f} %")

    def _pad_cal_start(self):
        self._pad_buf = []
        self._pad_t0 = time.monotonic()
        self.cal_p_lbl.setText("Čekám na 3D GPS fix (10 s)…")

    def _pad_cal_clear(self):
        self._pad_buf = None
        self._cmd("PARAM SET nav.pad_lat_deg 0")
        self._cmd("PARAM SET nav.pad_lon_deg 0")
        self._cmd("PARAM SAVE")
        self.cal_p_lbl.setText("Pevná rampa zrušena (počátek = místo zastrčení).")

    def _acc_capture(self):
        self._acc_buf = []
        self._cmd("RAW 1")
        self.cal_a_lbl.setText("Sbírám vzorky v klidu (2 s)…")

    def _acc_reset(self):
        self._acc_pts.clear()
        self._acc_buf = None
        self.cal_a_lbl.setText("Zachyceno poloh: 0 / 6")

    def _acc_fit_save(self):
        if fit_accel is None:
            QtWidgets.QMessageBox.warning(self, "Kalibrace", "Chybí balík numpy.")
            return
        try:
            res = fit_accel(self._acc_pts)
        except ValueError as e:
            QtWidgets.QMessageBox.warning(self, "Akcelerometr", str(e))
            return
        off, sc = res["off"], res["scale"]
        for ax, o, s in zip(("x", "y", "z"), off, sc):
            self._cmd(f"PARAM SET imu.acc_off_{ax} {o:.6f}")
            self._cmd(f"PARAM SET imu.acc_scale_{ax} {s:.6f}")
        self._cmd("PARAM SAVE")
        self.cal_a_lbl.setText(f"Uloženo! RMS reziduum = {res['resid_rms']*1000:.2f} mg")

    def _mag_toggle(self):
        self._mag_on = not self._mag_on
        self.b_mag_rec.setText("Zastavit sběr mag" if self._mag_on else "Spustit sběr mag")
        self._cmd("RAW 1" if self._mag_on else "RAW 0")

    def _mag_reset(self):
        self._mag_pts.clear()
        self.cal_m_lbl.setText("Vzorků: 0 | Pokrytí koule: 0 %")

    def _mag_fit_save(self):
        if fit_mag is None:
            QtWidgets.QMessageBox.warning(self, "Kalibrace", "Chybí balík numpy.")
            return
        try:
            res = fit_mag(self._mag_pts)
        except ValueError as e:
            QtWidgets.QMessageBox.warning(self, "Magnetometr", str(e))
            return
        hi, si = res["hard"], res["soft"]
        for ax, v in zip(("x", "y", "z"), hi):
            self._cmd(f"PARAM SET imu.mag_hi_{ax} {v:.4f}")
        for r in range(3):
            for c in range(3):
                self._cmd(f"PARAM SET imu.mag_si_{r}{c} {si[r, c]:.6f}")
        self._cmd("PARAM SAVE")
        self.cal_m_lbl.setText(
            f"Uloženo! |B|={res['field']:.1f} µT (odchylka {res['resid_before']*100:.1f}% → {res['resid_after']*100:.2f}%)"
        )

    # --------------------------------------------------------- Parameters
    def _handle_param_line(self, line: str):
        parts = line.split()
        if len(parts) == 2 and parts[1] == "END":
            self._rebuild_param_table()
            return
        if len(parts) >= 6:
            self.params[parts[1]] = (float(parts[2]), float(parts[3]), float(parts[4]), float(parts[5]))

    def _rebuild_param_table(self):
        self.prm_tab.setRowCount(len(self.params))
        for r, (k, (v, dv, mn, mx)) in enumerate(self.params.items()):
            it_k = QtWidgets.QTableWidgetItem(k)
            it_k.setFlags(it_k.flags() & ~Qt.ItemFlag.ItemIsEditable)
            it_v = QtWidgets.QTableWidgetItem(f"{v:g}")
            it_d = QtWidgets.QTableWidgetItem(f"{dv:g}")
            it_d.setFlags(it_d.flags() & ~Qt.ItemFlag.ItemIsEditable)
            it_r = QtWidgets.QTableWidgetItem(f"{mn:g} .. {mx:g}")
            it_r.setFlags(it_r.flags() & ~Qt.ItemFlag.ItemIsEditable)
            it_h = QtWidgets.QTableWidgetItem(PARAM_HELP.get(k, ""))
            it_h.setFlags(it_h.flags() & ~Qt.ItemFlag.ItemIsEditable)
            for c, it in enumerate((it_k, it_v, it_d, it_r, it_h)):
                self.prm_tab.setItem(r, c, it)
        self.prm_tab.resizeColumnsToContents()

    def _params_send_all(self):
        for r in range(self.prm_tab.rowCount()):
            k = self.prm_tab.item(r, 0).text()
            v = self.prm_tab.item(r, 1).text().replace(",", ".")
            try:
                fv = float(v)
            except ValueError:
                continue
            if k in self.params and abs(fv - self.params[k][0]) > 1e-6:
                self._cmd(f"PARAM SET {k} {fv:g}")
        self._cmd("PARAM LIST")

    def _params_reset_defaults(self):
        if QtWidgets.QMessageBox.question(self, "Parametry", "Obnovit všechny parametry na výchozí hodnoty?") == QtWidgets.QMessageBox.StandardButton.Yes:
            self._cmd("PARAM DEFAULT")
            self._cmd("PARAM LIST")

    # --------------------------------------------------------- LittleFS Flight Logs
    def _handle_log_line(self, line: str):
        if line.startswith("LOGINFO "):
            info = json.loads(line[8:])
            self.log_info_lbl.setText(
                f"LittleFS využito: {info['used_kb']} / {info['total_kb']} kB  (velikost záznamu {info['rec_sz']} B)"
            )
            self.log_tab.setRowCount(0)
        elif line.startswith("LOGFILE "):
            _, nm, sz, cnt = line.split()
            r = self.log_tab.rowCount()
            self.log_tab.insertRow(r)
            for c, txt in enumerate((nm, sz, cnt)):
                it = QtWidgets.QTableWidgetItem(txt)
                it.setFlags(it.flags() & ~Qt.ItemFlag.ItemIsEditable)
                self.log_tab.setItem(r, c, it)
        elif line.startswith("LOGBEGIN "):
            _, _nm, cnt = line.split()
            self._log_rows = []
            self._log_expect = max(1, int(cnt))
            self.log_prog.setMaximum(self._log_expect)
            self.log_prog.setValue(0)
        elif line.startswith("D "):
            try:
                rec = dlog.decode_flight_record(bytes.fromhex(line[2:]))
                if rec:
                    self._log_rows.append(rec)
                    self.log_prog.setValue(len(self._log_rows))
            except ValueError:
                pass
        elif line.startswith("LOGEND"):
            self._plot_flight_rows(self._log_rows)

    def _log_download_selected(self):
        row = self.log_tab.currentRow()
        if row < 0:
            if self.log_tab.rowCount() > 0:
                row = self.log_tab.rowCount() - 1
            else:
                return
        fn = self.log_tab.item(row, 0).text()
        self._cmd(f"LOG DUMP {fn}")

    def _plot_flight_rows(self, rows: list[dict]):
        if not rows:
            return
        t0 = rows[0]["t_s"]
        ts = [r["t_s"] - t0 for r in rows]
        self.lc_alt.set_series(ts, [[r["pz"] for r in rows]])
        self.lc_vel.set_series(ts, [[r["vz"] for r in rows], [r["vx"] for r in rows], [r["vy"] for r in rows]])
        self.lc_acc.set_series(ts, [[r["az"] for r in rows], [r["ax"] for r in rows], [r["ay"] for r in rows]])
        self.lc_exp.set_series(ts, [
            [r.get("tvc_x_deg", 0.0) for r in rows],
            [r.get("tvc_y_deg", 0.0) for r in rows],
            [r.get("exp_rms_uv", 0.0) / 100.0 for r in rows],
        ])
        max_h = max(r["pz"] for r in rows)
        self.log_info_lbl.setText(
            f"Staženo {len(rows)} záznamů | Délka {ts[-1]:.1f} s | Max výška {max_h:.2f} m"
        )

    def _log_export_csv(self):
        if not self._log_rows:
            return
        path, _ = QtWidgets.QFileDialog.getSaveFileName(self, "Exportovat let do CSV", "daucus_flight.csv", "CSV (*.csv)")
        if path:
            dlog.write_csv(self._log_rows, path)

    def _log_open_csv(self):
        path, _ = QtWidgets.QFileDialog.getOpenFileName(self, "Otevřít letový CSV", "", "CSV (*.csv)")
        if not path:
            return
        rows = []
        with open(path, encoding="utf-8") as f:
            for r in csv.DictReader(f):
                rows.append({
                    "t_s": float(r["t_s"]),
                    "px": float(r["px"]), "py": float(r["py"]), "pz": float(r["pz"]),
                    "vx": float(r["vx"]), "vy": float(r["vy"]), "vz": float(r["vz"]),
                    "ax": float(r["ax"]), "ay": float(r["ay"]), "az": float(r["az"]),
                    "exp_rms_uv": float(r.get("exp_rms_uv", 0)),
                    "tvc_x_deg": float(r.get("tvc_x_deg", 0)),
                    "tvc_y_deg": float(r.get("tvc_y_deg", 0)),
                })
        self._log_rows = rows
        self._plot_flight_rows(rows)

    def _log_erase(self):
        if QtWidgets.QMessageBox.question(self, "Smazat flash", "Smazat všechny letové záznamy z interní flash XIAO RP2350?") == QtWidgets.QMessageBox.StandardButton.Yes:
            self._cmd("LOG ERASE")
            self._cmd("LOG LIST")

    # --------------------------------------------------------- Experiment W25Q64 Dump
    def _exp_dump_start(self):
        if self.mode != "exp":
            QtWidgets.QMessageBox.information(
                self, "Experiment USB",
                "Pro stažení plného 8 MB záznamu připojte USB přímo k experimentální desce."
            )
            return
        self._exp_rows = []
        self._exp_dump_got = 0
        self._cmd("DUMP")

    def _handle_exp_dump_line(self, line: str):
        if line.startswith("EXPDUMP BEGIN "):
            self._exp_dump_expect = max(1, int(line.split()[2]))
            self.exp_prog.setMaximum(self._exp_dump_expect)
            self.exp_prog.setValue(0)
        elif line.startswith("X "):
            try:
                pg = bytes.fromhex(line[2:])
                self._exp_rows.extend(dlog.decode_exp_page(pg))
                self._exp_dump_got += 1
                self.exp_prog.setValue(self._exp_dump_got)
            except ValueError:
                pass
        elif line.startswith("EXPDUMP END"):
            self.exp_info.setText(f"Staženo {len(self._exp_rows)} vysokorychlostních vzorků z W25Q64.")
            if self._exp_rows:
                step = max(1, len(self._exp_rows) // 2000)
                sub = self._exp_rows[::step]
                t0 = sub[0]["t_s"]
                self.ch_exp.set_series(
                    [r["t_s"] - t0 for r in sub],
                    [[r["ch0_uv"] for r in sub], [r["ch1_uv"] for r in sub], [r["ch2_uv"] for r in sub]],
                )

    def _exp_export_csv(self):
        if not self._exp_rows:
            return
        path, _ = QtWidgets.QFileDialog.getSaveFileName(self, "Exportovat flutter CSV", "daucus_flutter.csv", "CSV (*.csv)")
        if path:
            dlog.write_csv(self._exp_rows, path)

    def closeEvent(self, ev):
        self.worker.stop()
        if self._lora_csv_file:
            self._lora_csv_file.close()
        super().closeEvent(ev)


def main() -> int:
    ap = argparse.ArgumentParser(description="Daucus diagnostic & telemetry GUI")
    ap.add_argument("--port", help="Serial port (e.g. COM5 or /dev/ttyACM0)")
    ap.add_argument("--demo", action="store_true", help="Run with built-in simulated flight")
    args = ap.parse_args()

    app = QtWidgets.QApplication(sys.argv)
    app.setStyleSheet(QSS)
    win = DaucusDiagWindow(initial_port=args.port, demo=args.demo)
    win.show()
    return app.exec()


if __name__ == "__main__":
    raise SystemExit(main())
