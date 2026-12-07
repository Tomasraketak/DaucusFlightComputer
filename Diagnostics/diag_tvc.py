"""
Daucus — "TVC & PID Simulátor" tab for daucus_diag.py.

Lets the user enter physical parameters of their TVC rocket (mass wet/dry,
MMOI wet/dry, COM, CP, TVC pivot position, motor thrust curve or .eng file,
servo speed/lag, wind & initial tilt), runs an integrated nonlinear flight
simulation on PC to optimize ideal robust PID gains (Kp, Ki, Kd), visualizes
response curves (nominal, +25% thrust / slower servo, -25% thrust), and sends
the resulting PID & TVC settings straight to the Daucus flash in one click.
"""
from __future__ import annotations

import threading
from PyQt6 import QtCore, QtWidgets
from PyQt6.QtCore import pyqtSignal

from daucus_widgets import Card, StripChart, button, label
import tvc_sim as ts


class _OptSignals(QtCore.QObject):
    progress = pyqtSignal(int)
    done = pyqtSignal(dict)
    failed = pyqtSignal(str)


def _spin(val: float, lo: float, hi: float, step: float, dec: int = 2, suffix: str = "") -> QtWidgets.QDoubleSpinBox:
    sb = QtWidgets.QDoubleSpinBox()
    sb.setRange(lo, hi)
    sb.setSingleStep(step)
    sb.setDecimals(dec)
    sb.setValue(val)
    if suffix:
        sb.setSuffix(suffix)
    return sb


class TvcSimTab(QtWidgets.QWidget):
    def __init__(self, win):
        super().__init__()
        self.win = win
        self._custom_curve: list[tuple[float, float]] | None = None
        self._custom_motor_name: str = ""
        self._opt_running = False
        self._sig = _OptSignals()
        self._sig.progress.connect(self._on_opt_progress)
        self._sig.done.connect(self._on_opt_done)
        self._sig.failed.connect(self._on_opt_fail)

        scroll = QtWidgets.QScrollArea()
        scroll.setWidgetResizable(True)
        scroll.setFrameShape(QtWidgets.QFrame.Shape.NoFrame)
        inner = QtWidgets.QWidget()
        scroll.setWidget(inner)

        outer = QtWidgets.QVBoxLayout(self)
        outer.setContentsMargins(0, 0, 0, 0)
        outer.addWidget(scroll)

        grid = QtWidgets.QGridLayout(inner)
        grid.setContentsMargins(16, 14, 16, 14)
        grid.setSpacing(12)

        # ---- Left: Rocket physical parameters
        c_phys = Card("Parametry TVC rakety", "Hmotnost · MMOI · COM · CP · Tryska (vzdálenosti od špičky)")
        pg = QtWidgets.QGridLayout()
        pg.setSpacing(6)

        self.in_mwet   = _spin(0.65, 0.05, 50.0, 0.05, 3, " kg")
        self.in_mdry   = _spin(0.59, 0.05, 50.0, 0.05, 3, " kg")
        self.in_iwet   = _spin(0.045, 0.0005, 20.0, 0.005, 4, " kg·m²")
        self.in_idry   = _spin(0.040, 0.0005, 20.0, 0.005, 4, " kg·m²")
        self.in_len    = _spin(820.0, 150.0, 4000.0, 10.0, 0, " mm")
        self.in_diam   = _spin(75.0, 18.0, 400.0, 1.0, 1, " mm")
        self.in_com_w  = _spin(420.0, 50.0, 3500.0, 5.0, 1, " mm")
        self.in_com_d  = _spin(390.0, 50.0, 3500.0, 5.0, 1, " mm")
        self.in_cp     = _spin(340.0, 50.0, 3500.0, 5.0, 1, " mm")
        self.in_noz    = _spin(780.0, 100.0, 4000.0, 5.0, 1, " mm")
        self.in_cd     = _spin(0.55, 0.15, 2.0, 0.05, 2, "")
        self.in_cna    = _spin(2.2, 0.0, 25.0, 0.2, 1, " /rad")

        rows_phys = [
            ("Hmotnost mokrá (start):", self.in_mwet, "Hmotnost suchá (po vyhoření):", self.in_mdry),
            ("MMOI mokrý (Ixx):", self.in_iwet, "MMOI suchý (Ixx):", self.in_idry),
            ("COM mokrý (od špičky):", self.in_com_w, "COM suchý (od špičky):", self.in_com_d),
            ("CP (od špičky):", self.in_cp, "Čep TVC trysky (od špičky):", self.in_noz),
            ("Délka rakety:", self.in_len, "Průměr trupu:", self.in_diam),
            ("Odpor Cd:", self.in_cd, "Cnα (bez křidélek ≈ 2):", self.in_cna),
        ]
        for r, (l1, w1, l2, w2) in enumerate(rows_phys):
            pg.addWidget(label(l1, "muted"), r, 0)
            pg.addWidget(w1, r, 1)
            pg.addWidget(label(l2, "muted"), r, 2)
            pg.addWidget(w2, r, 3)

        c_phys.lay.addLayout(pg)
        rm = QtWidgets.QHBoxLayout()
        b_est = button("Odhadnout MMOI z délky a hmotnosti", "", "Aproximace válcem: m·(L²/12 + r²/4)")
        b_est.clicked.connect(self._estimate_mmoi)
        self.geom_summary = label("", "subtle")
        rm.addWidget(b_est)
        rm.addSpacing(10)
        rm.addWidget(self.geom_summary, 1)
        c_phys.lay.addLayout(rm)
        for sb in (self.in_com_w, self.in_com_d, self.in_cp, self.in_noz, self.in_diam, self.in_mwet):
            sb.valueChanged.connect(self._update_geom_summary)
        grid.addWidget(c_phys, 0, 0)

        # ---- Right: Motor, TVC servo dynamics & flight conditions
        c_mot = Card("Motor, TVC mechanika a podmínky simulace", "RASP .eng · zpoždění serva · vítr")
        mg = QtWidgets.QGridLayout()
        mg.setSpacing(6)

        self.in_motor = QtWidgets.QComboBox()
        self.in_motor.addItems(list(ts.MOTOR_PRESETS.keys()))
        self.in_motor.currentTextChanged.connect(self._on_motor_changed)
        b_eng = button("Načíst .eng…", "", "Import tahové křivky z ThrustCurve.org / OpenRocket")
        b_eng.clicked.connect(self._load_eng)
        mr = QtWidgets.QHBoxLayout()
        mr.addWidget(self.in_motor, 1)
        mr.addWidget(b_eng)

        self.in_cthr   = _spin(15.0, 1.0, 500.0, 1.0, 1, " N")
        self.in_cburn  = _spin(3.0, 0.3, 20.0, 0.1, 2, " s")
        self.in_gmax   = _spin(7.0, 2.0, 20.0, 0.5, 1, " °")
        self.in_tau    = _spin(30.0, 5.0, 150.0, 5.0, 0, " ms")
        self.in_rate   = _spin(140.0, 20.0, 600.0, 10.0, 0, " °/s")
        self.in_delay  = _spin(12.0, 2.0, 60.0, 1.0, 0, " ms")
        self.in_link   = _spin(2.5, 0.5, 10.0, 0.1, 2, " :1")
        self.in_tilt0  = _spin(5.0, 0.0, 25.0, 0.5, 1, " °")
        self.in_wind   = _spin(3.0, 0.0, 15.0, 0.5, 1, " m/s")
        self.in_misal  = _spin(1.0, 0.0, 5.0, 0.2, 1, " °")
        self.in_prof   = QtWidgets.QComboBox()
        self.in_prof.addItems(list(ts.TUNING_PROFILES.keys()))

        mg.addWidget(label("Motor:", "muted"), 0, 0)
        mg.addLayout(mr, 0, 1, 1, 3)
        rows_mot = [
            ("Vlastní tah:", self.in_cthr, "Vlastní doba hoření:", self.in_cburn),
            ("Max. výchylka trysky:", self.in_gmax, "Převod servo : tryska:", self.in_link),
            ("Čas. konstanta serva τ:", self.in_tau, "Max. rychlost trysky:", self.in_rate),
            ("Dopravní zpoždění:", self.in_delay, "Nesouosost tahu (test Ki):", self.in_misal),
            ("Počáteční náklon:", self.in_tilt0, "Boční vítr:", self.in_wind),
            ("Styl ladění PID:", self.in_prof, "", None),
        ]
        for r, (l1, w1, l2, w2) in enumerate(rows_mot, start=1):
            mg.addWidget(label(l1, "muted"), r, 0)
            mg.addWidget(w1, r, 1)
            if w2 is not None:
                mg.addWidget(label(l2, "muted"), r, 2)
                mg.addWidget(w2, r, 3)
        c_mot.lay.addLayout(mg)
        grid.addWidget(c_mot, 0, 1)

        # ---- Middle full-width: PID Result & Controls
        c_pid = Card("Výpočet ideálního PID a nahrání do rakety",
                     "Dvoufázová robustní optimalizace (nominální tah, +25 % tah + pomalejší servo, −25 % tah)")
        pr = QtWidgets.QHBoxLayout()
        self.b_opt = button("Spočítat ideální PID (simulace)", "primary")
        self.b_opt.clicked.connect(self._run_optimize)
        self.b_sim = button("Spustit simulaci s těmito PID")
        self.b_sim.clicked.connect(self._run_manual_sim)
        self.b_upload = button("Nahrát PID & zapnout TVC v raketě", "primary",
                               "Odešle tvc.enable=1, tvc.kp/ki/kd/max_deg/us_per_deg a provede PARAM SAVE")
        self.b_upload.clicked.connect(self._upload_pid)

        self.out_kp = _spin(0.60, 0.0, 10.0, 0.05, 4, "")
        self.out_ki = _spin(0.15, 0.0, 10.0, 0.05, 4, "")
        self.out_kd = _spin(0.12, 0.0, 5.0, 0.01, 4, "")

        pr.addWidget(self.b_opt)
        pr.addWidget(self.b_sim)
        pr.addSpacing(12)
        pr.addWidget(label("Kp:", "muted"))
        pr.addWidget(self.out_kp)
        pr.addWidget(label("Ki:", "muted"))
        pr.addWidget(self.out_ki)
        pr.addWidget(label("Kd:", "muted"))
        pr.addWidget(self.out_kd)
        pr.addSpacing(12)
        pr.addWidget(self.b_upload)
        pr.addStretch(1)
        c_pid.lay.addLayout(pr)

        pr2 = QtWidgets.QHBoxLayout()
        self.opt_prog = QtWidgets.QProgressBar()
        self.opt_prog.setMaximumWidth(200)
        self.opt_prog.setValue(0)
        self.res_lbl = label("Zadejte parametry rakety a klikněte na „Spočítat ideální PID“.", "value")
        self.res_lbl.setWordWrap(True)
        pr2.addWidget(self.opt_prog)
        pr2.addWidget(self.res_lbl, 1)
        c_pid.lay.addLayout(pr2)
        grid.addWidget(c_pid, 1, 0, 1, 2)

        # ---- Bottom: 4 Simulation Charts
        self.ch_tilt  = StripChart("Náklon rakety θ (nominální / +25 % tah / −25 % tah)",
                                   ["Nom [°]", "+25% [°]", "-25% [°]"], "°", maxlen=4000)
        self.ch_delta = StripChart("Výchylka TVC trysky δ", ["Skutečná δ [°]", "Příkaz PID [°]"], "°", maxlen=4000)
        self.ch_traj  = StripChart("Trajektorie letu", ["Výška h [m]", "Drift x [m]"], "m", maxlen=4000)
        self.ch_mot   = StripChart("Motor & úhlová rychlost", ["Tah T [N]", "ω [°/s]"], "", maxlen=4000)
        for ch in (self.ch_tilt, self.ch_delta, self.ch_traj, self.ch_mot):
            ch.setMinimumHeight(180)
        grid.addWidget(self.ch_tilt, 2, 0)
        grid.addWidget(self.ch_delta, 2, 1)
        grid.addWidget(self.ch_traj, 3, 0)
        grid.addWidget(self.ch_mot, 3, 1)

        self._on_motor_changed(self.in_motor.currentText())
        self._update_geom_summary()

    def _on_motor_changed(self, name: str):
        is_custom = name.startswith("Vlastní")
        self.in_cthr.setEnabled(is_custom)
        self.in_cburn.setEnabled(is_custom)
        if not is_custom:
            self._custom_curve = None
            p = ts.MOTOR_PRESETS[name]
            self.in_cburn.setValue(p["burn_s"])
            self.in_mdry.setValue(max(0.05, self.in_mwet.value() - p["prop_kg"]))
        self._update_geom_summary()

    def _estimate_mmoi(self):
        L = self.in_len.value() * 1e-3
        D = self.in_diam.value() * 1e-3
        self.in_iwet.setValue(ts.estimate_mmoi_cylinder(self.in_mwet.value(), L, D))
        self.in_idry.setValue(ts.estimate_mmoi_cylinder(self.in_mdry.value(), L, D))

    def _update_geom_summary(self):
        com = 0.5 * (self.in_com_w.value() + self.in_com_d.value())
        l_tvc = self.in_noz.value() - com
        stab_cal = (self.in_cp.value() - com) / max(1.0, self.in_diam.value())
        us_deg = self.in_link.value() * 10.0
        self.geom_summary.setText(
            f"Rameno TVC L = {l_tvc:.0f} mm  |  Statická rezerva (CP−COM)/D = {stab_cal:+.2f} kal.  |  "
            f"Odhad tvc.us_per_deg ≈ {us_deg:.1f} µs/°"
        )

    def _load_eng(self):
        path, _ = QtWidgets.QFileDialog.getOpenFileName(
            self, "Načíst tahovou křivku RASP (.eng)", "", "RASP Engine (*.eng *.txt);;Vše (*)"
        )
        if not path:
            return
        try:
            text = open(path, encoding="utf-8", errors="replace").read()
            name, prop_kg, pts = ts.parse_rasp_eng(text)
        except Exception as e:
            QtWidgets.QMessageBox.warning(self, "Import .eng", str(e))
            return
        self._custom_curve = pts
        self._custom_motor_name = name
        self.in_mdry.setValue(max(0.05, self.in_mwet.value() - prop_kg))
        self.res_lbl.setText(f"Načten motor „{name}“ ({len(pts)} bodů, doba {pts[-1][0]:.2f} s, palivo {prop_kg*1000:.0f} g).")

    def _build_spec(self) -> ts.RocketSpec:
        mname = self.in_motor.currentText()
        if self._custom_curve is not None:
            curve = list(self._custom_curve)
        elif mname in ts.MOTOR_PRESETS:
            curve = list(ts.MOTOR_PRESETS[mname]["curve"])
        else:
            curve = []
        return ts.RocketSpec(
            mass_wet_kg=self.in_mwet.value(),
            mass_dry_kg=min(self.in_mwet.value(), self.in_mdry.value()),
            mmoi_wet=self.in_iwet.value(),
            mmoi_dry=self.in_idry.value(),
            com_wet_m=self.in_com_w.value() * 1e-3,
            com_dry_m=self.in_com_d.value() * 1e-3,
            cp_m=self.in_cp.value() * 1e-3,
            nozzle_m=self.in_noz.value() * 1e-3,
            diameter_m=self.in_diam.value() * 1e-3,
            cd=self.in_cd.value(),
            cn_alpha=self.in_cna.value(),
            thrust_curve=curve,
            custom_thrust_n=self.in_cthr.value(),
            custom_burn_s=self.in_cburn.value(),
            max_gimbal_deg=self.in_gmax.value(),
            i_max_deg=min(self.in_gmax.value() * 0.5, 4.0),
            servo_tau_s=self.in_tau.value() * 1e-3,
            servo_rate_dps=self.in_rate.value(),
            loop_delay_ms=self.in_delay.value(),
            linkage_ratio=self.in_link.value(),
            init_tilt_deg=self.in_tilt0.value(),
            wind_mps=self.in_wind.value(),
            misalignment_deg=self.in_misal.value(),
            profile=self.in_prof.currentText(),
        )

    def _run_optimize(self):
        if self._opt_running:
            return
        spec = self._build_spec()
        if spec.avg_thrust() <= spec.mass_wet_kg * ts.GRAVITY * 1.05:
            QtWidgets.QMessageBox.warning(
                self, "Nízký tah (TWR < 1.05)",
                f"Průměrný tah motoru ({spec.avg_thrust():.1f} N) nestačí ke zvednutí rakety ({spec.mass_wet_kg*9.81:.1f} N)."
            )
            return
        self._opt_running = True
        self.b_opt.setEnabled(False)
        self.opt_prog.setValue(0)
        self.res_lbl.setText("Optimalizuji ideální PID přes nelineární letovou simulaci…")

        def worker():
            try:
                res = ts.optimize_tvc_pid(spec, progress_cb=lambda p: self._sig.progress.emit(p))
                self._sig.done.emit(res)
            except Exception as e:
                self._sig.failed.emit(str(e))

        threading.Thread(target=worker, daemon=True).start()

    def _on_opt_progress(self, pct: int):
        self.opt_prog.setValue(pct)

    def _on_opt_fail(self, msg: str):
        self._opt_running = False
        self.b_opt.setEnabled(True)
        self.res_lbl.setText(f"Chyba optimalizace: {msg}")

    def _on_opt_done(self, res: dict):
        self._opt_running = False
        self.b_opt.setEnabled(True)
        self.out_kp.setValue(res["kp"])
        self.out_ki.setValue(res["ki"])
        self.out_kd.setValue(res["kd"])
        self._display_results(res)

    def _run_manual_sim(self):
        spec = self._build_spec()
        kp, ki, kd = self.out_kp.value(), self.out_ki.value(), self.out_kd.value()
        spec_slow = ts.RocketSpec(**{k: getattr(spec, k) for k in spec.__dataclass_fields__})
        spec_slow.servo_tau_s = spec.servo_tau_s * 1.30
        spec_slow.loop_delay_ms = spec.loop_delay_ms + 5.0
        sim_nom = ts.simulate_tvc(spec, kp, ki, kd, thrust_scale=1.0, include_coast=True)
        sim_hi  = ts.simulate_tvc(spec_slow, kp, ki, kd, thrust_scale=1.25, include_coast=False)
        sim_lo  = ts.simulate_tvc(spec, kp, ki, kd, thrust_scale=0.75, include_coast=False)
        _, _, _, B, _ = ts.analytical_pid_seed(spec)
        import math
        wn = math.sqrt(max(1e-4, kp * B))
        zeta = (kd * B) / (2.0 * wn)
        pm = max(0.0, min(85.0, math.degrees(math.atan2(2.0 * zeta, 1.0) - wn * (spec.servo_tau_s + spec.loop_delay_ms * 1e-3))))
        self._display_results({
            "kp": kp, "ki": ki, "kd": kd, "B": B,
            "wn_hz": wn / (2.0 * math.pi), "zeta": zeta, "phase_margin_deg": pm,
            "twr_avg": spec.avg_thrust() / (spec.mass_wet_kg * ts.GRAVITY),
            "sim_nom": sim_nom, "sim_hi": sim_hi, "sim_lo": sim_lo,
        })

    def _display_results(self, res: dict):
        s: ts.SimResult = res["sim_nom"]
        sh: ts.SimResult = res["sim_hi"]
        sl: ts.SimResult = res["sim_lo"]
        ok_all = s.stable and sh.stable and sl.stable
        verdict = "STABILNÍ (včetně ±25 % tahu)" if ok_all else "NESTABILNÍ — snižte Kp nebo zvyšte Kd!"
        self.res_lbl.setText(
            f"{verdict}  |  Kp={res['kp']:.4f}, Ki={res['ki']:.4f}, Kd={res['kd']:.4f}  |  "
            f"ωn={res['wn_hz']:.2f} Hz, ζ={res['zeta']:.2f}, PM={res['phase_margin_deg']:.0f}°  |  "
            f"TWR={res['twr_avg']:.2f}, max náklon={s.max_tilt_deg:.1f}°, konec={s.final_tilt_deg:.2f}°, "
            f"max δ={s.max_delta_deg:.1f}°, apogeum={s.apogee_m:.0f} m, drift={s.drift_m:+.1f} m"
        )
        # Align lengths for multi-curve tilt plot (burn window)
        n = min(len(s.t), len(sh.t), len(sl.t))
        self.ch_tilt.set_series(s.t[:n], [s.theta_deg[:n], sh.theta_deg[:n], sl.theta_deg[:n]])
        self.ch_delta.set_series(s.t[:n], [s.delta_deg[:n], s.cmd_deg[:n]])
        self.ch_traj.set_series(s.t, [s.alt_m, s.x_m])
        self.ch_mot.set_series(s.t[:n], [s.thrust_n[:n], s.omega_dps[:n]])

    def _upload_pid(self):
        if not self.win.connected:
            QtWidgets.QMessageBox.information(
                self, "Nahrát do rakety",
                "Nejprve připojte letový počítač Daucus přes USB (nebo spusťte Demo)."
            )
            return
        spec = self._build_spec()
        cmds = [
            "PARAM SET tvc.enable 1",
            f"PARAM SET tvc.kp {self.out_kp.value():.4f}",
            f"PARAM SET tvc.ki {self.out_ki.value():.4f}",
            f"PARAM SET tvc.kd {self.out_kd.value():.4f}",
            f"PARAM SET tvc.max_deg {spec.max_gimbal_deg:.2f}",
            f"PARAM SET tvc.i_max_deg {spec.i_max_deg:.2f}",
            f"PARAM SET tvc.us_per_deg {spec.us_per_nozzle_deg():.1f}",
            "PARAM SAVE",
            "PARAM LIST",
        ]
        for c in cmds:
            self.win._cmd(c)
        QtWidgets.QMessageBox.information(
            self, "TVC PID uloženo",
            f"Do flash paměti Daucusu bylo uloženo:\n"
            f"  tvc.enable = 1\n"
            f"  tvc.kp = {self.out_kp.value():.4f}\n"
            f"  tvc.ki = {self.out_ki.value():.4f}\n"
            f"  tvc.kd = {self.out_kd.value():.4f}\n"
            f"  tvc.max_deg = {spec.max_gimbal_deg:.1f}°\n"
            f"  tvc.us_per_deg = {spec.us_per_nozzle_deg():.1f} µs/°\n\n"
            f"Tip: v záložce „Servo a testy“ ověřte v TEST režimu směr výchylek (tvc.x_sign / tvc.y_sign) a trimy."
        )
