"""
Daucus — Nonlinear TVC Rocket Flight Simulator & Automatic Ideal PID Optimizer

Pure Python (stdlib math only — no scipy required), mirrors the exact 200 Hz
PID control law running on Daucus_FC (common/daucus_tvc.h):
    delta_cmd = clamp(Kp * err_deg + I_term - Kd * rate_dps, -max_deg, +max_deg)

Physics modelled in the 2-D pitch/translation plane:
  - Time-varying mass m(t), transverse MMOI I(t), COM(t), TVC moment arm L_tvc(t)
  - Realistic thrust curve T(t) (built-in motor presets, custom thrust/burn, or
    RASP .eng file import from ThrustCurve.org / OpenRocket)
  - Aerodynamic normal force (Cn_alpha, crosswind, angle of attack), drag (Cd),
    and pitch rotational damping
  - Actuator dynamics: transport delay (IMU + filter + PWM), 1st-order servo lag
    (tau_s), slew rate limit (deg/s), symmetric gimbal saturation (+-max_deg),
    and static thrust misalignment (tests integral trim!)
  - 2-stage robust PID optimizer:
      1) Analytical bandwidth-safe seed from B = T * L_tvc / I and servo phase lag
      2) Multi-scenario Nelder-Mead optimization across nominal, +25% thrust,
         and -25% thrust flights (minimizing ITAE + overshoot + servo chatter)
"""
from __future__ import annotations

from dataclasses import dataclass, field
import math

RHO_AIR = 1.225
GRAVITY = 9.80665

# Built-in popular TVC model rocket motor thrust curves: (t [s], thrust [N])
MOTOR_PRESETS: dict[str, dict] = {
    "Estes F15 (29 mm, 3.45 s)": {
        "burn_s": 3.45,
        "prop_kg": 0.060,
        "curve": [
            (0.00, 0.0), (0.08, 6.0), (0.20, 18.0), (0.42, 25.0),
            (0.65, 19.5), (1.00, 15.5), (2.00, 14.5), (3.10, 13.5),
            (3.35, 7.0), (3.45, 0.0),
        ],
    },
    "Klima D3 (18 mm, 5.5 s)": {
        "burn_s": 5.50,
        "prop_kg": 0.017,
        "curve": [
            (0.00, 0.0), (0.10, 7.5), (0.35, 9.2), (0.75, 4.2),
            (1.50, 3.2), (4.80, 2.8), (5.30, 1.5), (5.50, 0.0),
        ],
    },
    "Klima D9 (18 mm, 2.1 s)": {
        "burn_s": 2.10,
        "prop_kg": 0.016,
        "curve": [
            (0.00, 0.0), (0.08, 12.0), (0.22, 19.0), (0.45, 11.5),
            (1.20, 9.2), (1.90, 8.2), (2.10, 0.0),
        ],
    },
    "AeroTech E15 (24 mm, 2.5 s)": {
        "burn_s": 2.50,
        "prop_kg": 0.022,
        "curve": [
            (0.00, 0.0), (0.06, 22.0), (0.20, 24.5), (0.60, 18.0),
            (1.60, 15.0), (2.30, 11.0), (2.50, 0.0),
        ],
    },
    "AeroTech F12 (24 mm, 3.4 s)": {
        "burn_s": 3.40,
        "prop_kg": 0.030,
        "curve": [
            (0.00, 0.0), (0.08, 18.0), (0.25, 22.0), (0.60, 15.0),
            (2.00, 12.0), (3.15, 10.5), (3.40, 0.0),
        ],
    },
    "AeroTech G40 (29 mm, 2.8 s)": {
        "burn_s": 2.80,
        "prop_kg": 0.060,
        "curve": [
            (0.00, 0.0), (0.05, 45.0), (0.18, 55.0), (0.60, 44.0),
            (1.80, 39.0), (2.60, 26.0), (2.80, 0.0),
        ],
    },
    "Vlastní motor (konst. tah)": {
        "burn_s": 3.00,
        "prop_kg": 0.050,
        "curve": [],
    },
}

TUNING_PROFILES = {
    "Vyvážený (doporučeno)": {"zeta": 0.90, "bw_div": 4.5, "target_pm": 45.0, "w_chatter": 0.25, "w_over": 1.8},
    "Konzervativní (hladký)": {"zeta": 1.10, "bw_div": 5.8, "target_pm": 55.0, "w_chatter": 0.45, "w_over": 2.6},
    "Rychlý (agresivní)":     {"zeta": 0.75, "bw_div": 3.5, "target_pm": 35.0, "w_chatter": 0.10, "w_over": 1.1},
}


@dataclass
class RocketSpec:
    # Mass & Inertia
    mass_wet_kg: float = 0.65
    mass_dry_kg: float = 0.59
    mmoi_wet: float = 0.045        # transverse moment of inertia [kg*m^2]
    mmoi_dry: float = 0.040        # post-burnout MMOI [kg*m^2]

    # Geometry (measured from nose tip, OpenRocket convention) [m]
    com_wet_m: float = 0.42        # Center of Mass (wet) from nose [m]
    com_dry_m: float = 0.39        # Center of Mass (dry) from nose [m]
    cp_m: float = 0.34             # Center of Pressure from nose [m] (finless: ahead of COM!)
    nozzle_m: float = 0.78         # TVC gimbal pivot from nose [m]
    diameter_m: float = 0.075      # airframe diameter [m]
    cd: float = 0.55               # axial drag coefficient
    cn_alpha: float = 2.2          # normal force slope [1/rad] (~2.0 body only, ~8 with small fins)

    # Motor
    thrust_curve: list[tuple[float, float]] = field(
        default_factory=lambda: list(MOTOR_PRESETS["Estes F15 (29 mm, 3.45 s)"]["curve"])
    )
    custom_thrust_n: float = 15.0
    custom_burn_s: float = 3.0

    # TVC Actuator
    max_gimbal_deg: float = 7.0
    i_max_deg: float = 3.0
    servo_tau_s: float = 0.030     # 1st-order servo lag [s]
    servo_rate_dps: float = 140.0  # max nozzle slew rate [deg/s]
    loop_delay_ms: float = 12.0    # IMU + filter + PWM transport delay [ms]
    linkage_ratio: float = 2.5     # servo_deg / nozzle_deg (for us_per_deg calculation)
    servo_us_per_servo_deg: float = 10.0  # typical 1000 us / 100 deg = 10 us/deg

    # Flight test disturbances
    init_tilt_deg: float = 5.0     # initial tip-off tilt leaving rail [deg]
    wind_mps: float = 3.0          # lateral crosswind [m/s]
    misalignment_deg: float = 1.0  # static motor/gimbal misalignment [deg]
    profile: str = "Vyvážený (doporučeno)"

    def burn_time(self) -> float:
        if self.thrust_curve:
            return max(0.2, self.thrust_curve[-1][0])
        return max(0.2, self.custom_burn_s)

    def thrust_at(self, t: float, scale: float = 1.0) -> float:
        if t < 0.0:
            return 0.0
        if not self.thrust_curve:
            tb = self.burn_time()
            if t > tb:
                return 0.0
            ramp = min(1.0, t / 0.08) * min(1.0, (tb - t) / 0.10)
            return self.custom_thrust_n * ramp * scale
        pts = self.thrust_curve
        if t >= pts[-1][0]:
            return 0.0
        for i in range(len(pts) - 1):
            t0, f0 = pts[i]
            t1, f1 = pts[i + 1]
            if t0 <= t <= t1:
                if t1 <= t0:
                    return f1 * scale
                u = (t - t0) / (t1 - t0)
                return (f0 + u * (f1 - f0)) * scale
        return 0.0

    def avg_thrust(self) -> float:
        tb = self.burn_time()
        n = 60
        s = sum(self.thrust_at(tb * (i + 0.5) / n) for i in range(n))
        return max(0.5, s / n)

    def l_tvc_avg(self) -> float:
        com = 0.5 * (self.com_wet_m + self.com_dry_m)
        return max(0.05, self.nozzle_m - com)

    def us_per_nozzle_deg(self) -> float:
        return max(2.0, min(120.0, self.linkage_ratio * self.servo_us_per_servo_deg))


def estimate_mmoi_cylinder(mass_kg: float, length_m: float, diameter_m: float) -> float:
    """Quick uniform-cylinder transverse MMOI estimate: m * (L^2 / 12 + r^2 / 4)."""
    r = 0.5 * diameter_m
    return mass_kg * (length_m * length_m / 12.0 + 0.25 * r * r)


def parse_rasp_eng(text: str) -> tuple[str, float, list[tuple[float, float]]]:
    """
    Parse a standard RASP .eng thrust curve file (ThrustCurve.org / OpenRocket).
    Returns (motor_name, prop_mass_kg, [(t_s, thrust_n), ...]).
    """
    name = "Importovaný motor"
    prop_kg = 0.05
    pts: list[tuple[float, float]] = [(0.0, 0.0)]
    header_seen = False
    for raw in text.splitlines():
        line = raw.strip()
        if not line or line.startswith(";"):
            continue
        parts = line.split()
        if not header_seen:
            header_seen = True
            name = parts[0]
            if len(parts) >= 5:
                try:
                    prop_kg = float(parts[4])
                except ValueError:
                    pass
            continue
        if len(parts) >= 2:
            try:
                t, f = float(parts[0]), float(parts[1])
                if t > pts[-1][0] or (t == 0.0 and len(pts) == 1):
                    if t == 0.0:
                        pts[0] = (0.0, f)
                    else:
                        pts.append((t, max(0.0, f)))
            except ValueError:
                continue
    if len(pts) < 2:
        raise ValueError("Soubor .eng neobsahuje platnou tahovou křivku.")
    if pts[-1][1] > 0.01:
        pts.append((pts[-1][0] + 0.05, 0.0))
    return name, prop_kg, pts


@dataclass
class SimResult:
    t: list[float]
    theta_deg: list[float]       # rocket tilt from vertical [deg]
    omega_dps: list[float]       # pitch rate [deg/s]
    delta_deg: list[float]       # actual nozzle angle [deg]
    cmd_deg: list[float]         # PID commanded angle [deg]
    alt_m: list[float]           # altitude [m]
    x_m: list[float]             # lateral drift [m]
    thrust_n: list[float]        # motor thrust [N]
    stable: bool
    max_tilt_deg: float
    final_tilt_deg: float
    settling_s: float
    max_delta_deg: float
    apogee_m: float
    drift_m: float
    itae: float
    chatter: float


def simulate_tvc(
    spec: RocketSpec,
    kp: float,
    ki: float,
    kd: float,
    thrust_scale: float = 1.0,
    init_tilt_deg: float | None = None,
    wind_mps: float | None = None,
    misalignment_deg: float | None = None,
    include_coast: bool = False,
    dt: float = 0.005,
) -> SimResult:
    """
    Simulate the TVC rocket at 200 Hz (dt = 5 ms) using the exact same PID law
    as common/daucus_tvc.h.
    """
    tb = spec.burn_time()
    t_end = (tb + 6.0) if include_coast else (tb + 0.35)
    area = math.pi * (0.5 * spec.diameter_m) ** 2

    tilt0 = spec.init_tilt_deg if init_tilt_deg is None else init_tilt_deg
    wind = spec.wind_mps if wind_mps is None else wind_mps
    misal = math.radians(spec.misalignment_deg if misalignment_deg is None else misalignment_deg)

    # State: vertical z, horizontal x, vz, vx, tilt theta [rad] (0 = upright), omega [rad/s]
    x = 0.0
    z = 0.0
    vx = 0.0
    vz = 0.0
    theta = math.radians(tilt0)
    omega = 0.0
    delta_act = 0.0   # actual gimbal angle [deg]
    integ = 0.0

    delay_steps = max(1, int(round((spec.loop_delay_ms * 1e-3) / dt)))
    cmd_queue = [0.0] * delay_steps

    ts, ths, oms, dls, cmds, alts, xs, thrs = [], [], [], [], [], [], [], []
    max_tilt = abs(tilt0)
    max_delta = 0.0
    itae = 0.0
    chatter = 0.0
    prev_cmd = 0.0
    stable = True
    settling_s = tb
    t_burn_end_tilt = 0.0
    rail_len = 0.6  # launch rod / rail [m] before rocket is free to rotate

    n_steps = int(t_end / dt)
    for k in range(n_steps + 1):
        t = k * dt
        T = spec.thrust_at(t, scale=thrust_scale)
        frac = min(1.0, t / tb)
        m = spec.mass_wet_kg + (spec.mass_dry_kg - spec.mass_wet_kg) * frac
        Ixx = max(1e-5, spec.mmoi_wet + (spec.mmoi_dry - spec.mmoi_wet) * frac)
        com = spec.com_wet_m + (spec.com_dry_m - spec.com_wet_m) * frac
        l_tvc = max(0.02, spec.nozzle_m - com)
        l_aero = spec.cp_m - com  # >0 = statically stable, <0 = finless unstable!

        # Rocket specific force magnitude (for burn-phase gating)
        acc_g = (T / (m * GRAVITY)) if m > 0 else 0.0

        # Exact Daucus_FC 200 Hz PID law:
        #   err_deg = target (0) - theta_deg = -theta_deg
        #   rate_dps = +omega_dps (d/dt(theta)) -> u = Kp*err + I - Kd*omega
        # Positive gimbal angle delta creates positive torque (+T*L*sin(delta))
        # rotating theta positively toward 0 when err > 0 (theta < 0).
        theta_deg = math.degrees(theta)
        omega_dps = math.degrees(omega)
        err_deg = -theta_deg

        if t <= tb and acc_g >= 1.2 and z >= 0.02:
            p_term = kp * err_deg
            d_term = -kd * omega_dps
            unsat = p_term + integ + d_term
            lim = spec.max_gimbal_deg
            sat_hi = (unsat >= lim) and (err_deg > 0.0)
            sat_lo = (unsat <= -lim) and (err_deg < 0.0)
            if ki > 0.0 and not sat_hi and not sat_lo:
                integ = max(-spec.i_max_deg, min(spec.i_max_deg, integ + ki * err_deg * dt))
            cmd = max(-lim, min(lim, p_term + integ + d_term))
        else:
            cmd = 0.0
            integ = 0.0

        # Transport delay + 1st-order servo lag + slew-rate limit
        cmd_queue.append(cmd)
        delayed_cmd = cmd_queue.pop(0)
        tau = max(1e-4, spec.servo_tau_s)
        want_dot = (delayed_cmd - delta_act) / tau
        want_dot = max(-spec.servo_rate_dps, min(spec.servo_rate_dps, want_dot))
        delta_act = max(-spec.max_gimbal_deg, min(spec.max_gimbal_deg, delta_act + want_dot * dt))

        # Record sample (decimate slightly for GUI plots while keeping metrics exact)
        if include_coast or (k % 2 == 0):
            ts.append(t)
            ths.append(theta_deg)
            oms.append(omega_dps)
            dls.append(delta_act)
            cmds.append(cmd)
            alts.append(z)
            xs.append(x)
            thrs.append(T)

        if t <= tb:
            if abs(theta_deg) > max_tilt:
                max_tilt = abs(theta_deg)
            if abs(delta_act) > max_delta:
                max_delta = abs(delta_act)
            if z > rail_len:
                itae += t * abs(theta_deg) * dt
                chatter += abs(cmd - prev_cmd)
                if abs(theta_deg) > 1.2:
                    settling_s = t
            t_burn_end_tilt = abs(theta_deg)
        prev_cmd = cmd

        if abs(theta_deg) > 75.0:
            stable = False
            if not include_coast:
                break

        # Aerodynamic forces (air velocity = rocket vel - crosswind)
        vax = vx - wind
        vaz = vz
        v2 = vax * vax + vaz * vaz
        v = math.sqrt(v2)
        q_dyn = 0.5 * RHO_AIR * v2

        # Angle of attack alpha between body nose (sin th, cos th) and velocity (vax, vaz)
        if v > 0.5:
            sn, cs = math.sin(theta), math.cos(theta)
            v_axial = vax * sn + vaz * cs
            v_lat = vax * cs - vaz * sn
            alpha = math.atan2(v_lat, max(0.5, abs(v_axial)))
            alpha_eff = max(-0.45, min(0.45, alpha))
            f_drag = q_dyn * area * spec.cd
            f_norm = q_dyn * area * spec.cn_alpha * alpha_eff
            # Aerodynamic restoring/destabilizing torque (l_aero = cp - com > 0 restores)
            # When nose tilts right (+theta) and wind blows right (+wind -> vax < 0 -> alpha < 0),
            # wind pushes tail left/right depending on CP vs COM.
            m_aero = -f_norm * l_aero
            # Pitch damping moment
            m_damp = -0.35 * RHO_AIR * v * area * (l_tvc * l_tvc) * omega
        else:
            f_drag = 0.0
            f_norm = 0.0
            m_aero = 0.0
            m_damp = 0.0

        # Thrust & TVC torque
        delta_rad = math.radians(delta_act) + misal
        t_axial = T * math.cos(delta_rad)
        t_lat = T * math.sin(delta_rad)
        # Positive delta_rad pushes tail in -normal direction -> positive +alpha_rot torque
        m_tvc = T * l_tvc * math.sin(delta_rad)

        # World-frame linear accelerations
        sn, cs = math.sin(theta), math.cos(theta)
        fx = (t_axial - f_drag) * sn - (t_lat + f_norm) * cs
        fz = (t_axial - f_drag) * cs + (t_lat + f_norm) * sn - m * GRAVITY

        ax = fx / m
        az = fz / m
        if z <= 0.0 and az < 0.0:
            az = 0.0
            ax = 0.0
            vz = 0.0
            vx = 0.0

        # Semi-implicit Euler integration
        vx += ax * dt
        vz += az * dt
        x += vx * dt
        z = max(0.0, z + vz * dt)

        if z >= rail_len or (t > 0.15 and T > m * GRAVITY):
            alpha_rot = (m_tvc + m_aero + m_damp) / Ixx
            omega += alpha_rot * dt
            theta += omega * dt
        else:
            # Constrained on launch rail at initial angle
            omega = 0.0

        # Stop coasting shortly after apogee if coasting
        if include_coast and t > tb + 0.5 and vz < -2.0:
            break

    return SimResult(
        t=ts, theta_deg=ths, omega_dps=oms, delta_deg=dls, cmd_deg=cmds,
        alt_m=alts, x_m=xs, thrust_n=thrs, stable=stable,
        max_tilt_deg=max_tilt, final_tilt_deg=t_burn_end_tilt,
        settling_s=settling_s, max_delta_deg=max_delta,
        apogee_m=max(alts) if alts else 0.0,
        drift_m=xs[-1] if xs else 0.0,
        itae=itae, chatter=chatter,
    )


def analytical_pid_seed(spec: RocketSpec) -> tuple[float, float, float, float, float]:
    """
    Stage 1: Analytical pole-placement PID estimate respecting servo phase lag.
    Returns (kp, ki, kd, B_control_effectiveness, wn_rad_s).
    """
    prof = TUNING_PROFILES.get(spec.profile, TUNING_PROFILES["Vyvážený (doporučeno)"])
    T_avg = spec.avg_thrust()
    L = spec.l_tvc_avg()
    I_avg = max(1e-5, 0.5 * (spec.mmoi_wet + spec.mmoi_dry))
    B = max(0.5, (T_avg * L) / I_avg)  # rad/s^2 per rad gimbal

    # Total actuator + digital lag sets the safe closed-loop bandwidth ceiling
    t_lag = max(0.008, spec.servo_tau_s + spec.loop_delay_ms * 1e-3)
    wn = min(14.0, max(2.2, 1.0 / (prof["bw_div"] * t_lag)))
    zeta = prof["zeta"]

    kp = max(0.05, min(8.0, (wn * wn) / B))
    kd = max(0.01, min(4.0, (2.0 * zeta * wn) / B))
    ki = max(0.02, min(4.0, (0.30 * wn * wn * wn) / (B * 3.0)))
    return kp, ki, kd, B, wn


def optimize_tvc_pid(spec: RocketSpec, progress_cb=None) -> dict:
    """
    Stage 2: Multi-scenario robust Nelder-Mead optimization around the analytical seed.
    Evaluates nominal, +25% thrust (with +30% servo lag!), and -25% thrust so the
    resulting PID stays rock-solid on real hardware with servo backlash & thrust variance.
    """
    prof = TUNING_PROFILES.get(spec.profile, TUNING_PROFILES["Vyvážený (doporučeno)"])
    kp0, ki0, kd0, B, _wn0 = analytical_pid_seed(spec)
    t_lag = spec.servo_tau_s + spec.loop_delay_ms * 1e-3

    # Stress-test copy with +30% slower servo for high-thrust robustness
    spec_slow = RocketSpec(**{k: getattr(spec, k) for k in spec.__dataclass_fields__})
    spec_slow.servo_tau_s = spec.servo_tau_s * 1.30
    spec_slow.loop_delay_ms = spec.loop_delay_ms + 5.0

    def phase_margin(kp: float, kd: float) -> tuple[float, float, float]:
        wn = math.sqrt(max(1e-4, kp * B))
        zeta = (kd * B) / (2.0 * wn)
        pm = math.degrees(math.atan2(2.0 * zeta, 1.0) - wn * t_lag)
        return wn, zeta, max(0.0, min(85.0, pm))

    def objective(vec: list[float]) -> float:
        kp, ki, kd = vec
        if kp < 0.02 or ki < 0.0 or kd < 0.005 or kp > 9.5 or ki > 8.0 or kd > 4.5:
            return 1e9
        wn, zeta, pm = phase_margin(kp, kd)
        # Hard guardrails for real flight hardware safety
        pm_pen = max(0.0, prof["target_pm"] - pm) ** 2 * 0.45
        zeta_pen = max(0.0, 0.65 - zeta) ** 2 * 40.0
        ki_pen = max(0.0, ki - 1.1 * kp) ** 2 * 8.0

        total = pm_pen + zeta_pen + ki_pen
        scenarios = (
            (spec,      1.00, 1.00),
            (spec_slow, 1.25, 0.70),
            (spec,      0.75, 0.55),
        )
        for sp, scale, wt in scenarios:
            r = simulate_tvc(sp, kp, ki, kd, thrust_scale=scale, include_coast=False, dt=0.01)
            if not r.stable:
                return 1e7 + r.max_tilt_deg * 1e4
            overshoot = max(0.0, r.max_tilt_deg - abs(spec.init_tilt_deg))
            sat_pen = max(0.0, r.max_delta_deg - 0.85 * spec.max_gimbal_deg) * 8.0
            cost = (
                r.itae
                + prof["w_over"] * overshoot
                + 1.6 * r.final_tilt_deg
                + prof["w_chatter"] * (r.chatter / max(1.0, spec.burn_time() * 25.0))
                + sat_pen
                + 0.03 * abs(r.drift_m)
            )
            total += wt * cost
        return total

    # Pure-Python Nelder-Mead simplex search in 3D (kp, ki, kd)
    simplex = [
        [kp0, ki0, kd0],
        [kp0 * 1.35, ki0, kd0],
        [kp0, max(0.02, ki0 * 1.45), kd0],
        [kp0, ki0, kd0 * 1.35],
    ]
    vals = [objective(p) for p in simplex]

    max_iter = 55
    for it in range(max_iter):
        order = sorted(range(4), key=lambda i: vals[i])
        simplex = [simplex[i] for i in order]
        vals = [vals[i] for i in order]
        if progress_cb and (it % 5 == 0):
            progress_cb(int(100 * it / max_iter))
        if vals[-1] - vals[0] < 1e-4:
            break

        c = [sum(simplex[i][d] for i in range(3)) / 3.0 for d in range(3)]
        xr = [c[d] + 1.0 * (c[d] - simplex[3][d]) for d in range(3)]
        fr = objective(xr)
        if vals[0] <= fr < vals[2]:
            simplex[3], vals[3] = xr, fr
            continue
        if fr < vals[0]:
            xe = [c[d] + 2.0 * (xr[d] - c[d]) for d in range(3)]
            fe = objective(xe)
            if fe < fr:
                simplex[3], vals[3] = xe, fe
            else:
                simplex[3], vals[3] = xr, fr
            continue
        xc = [c[d] + 0.5 * (simplex[3][d] - c[d]) for d in range(3)]
        fc = objective(xc)
        if fc < vals[3]:
            simplex[3], vals[3] = xc, fc
            continue
        for i in range(1, 4):
            simplex[i] = [simplex[0][d] + 0.5 * (simplex[i][d] - simplex[0][d]) for d in range(3)]
            vals[i] = objective(simplex[i])

    best_kp, best_ki, best_kd = simplex[0]
    if progress_cb:
        progress_cb(100)

    # Full 200 Hz verification runs (including coast to apogee for nominal)
    sim_nom = simulate_tvc(spec, best_kp, best_ki, best_kd, thrust_scale=1.0, include_coast=True, dt=0.005)
    sim_hi  = simulate_tvc(spec_slow, best_kp, best_ki, best_kd, thrust_scale=1.25, include_coast=False, dt=0.005)
    sim_lo  = simulate_tvc(spec, best_kp, best_ki, best_kd, thrust_scale=0.75, include_coast=False, dt=0.005)

    wn_opt, zeta_opt, pm_est = phase_margin(best_kp, best_kd)

    return {
        "kp": round(best_kp, 4),
        "ki": round(best_ki, 4),
        "kd": round(best_kd, 4),
        "seed": (round(kp0, 4), round(ki0, 4), round(kd0, 4)),
        "B": B,
        "wn_hz": wn_opt / (2.0 * math.pi),
        "zeta": zeta_opt,
        "phase_margin_deg": pm_est,
        "us_per_deg": round(spec.us_per_nozzle_deg(), 1),
        "l_tvc_mm": spec.l_tvc_avg() * 1000.0,
        "twr_avg": spec.avg_thrust() / (spec.mass_wet_kg * GRAVITY),
        "sim_nom": sim_nom,
        "sim_hi": sim_hi,
        "sim_lo": sim_lo,
    }
