"""
Daucus — Calibration fits (numpy only, no Qt) for Accelerometer & Magnetometer.

  fit_accel()        axis-aligned ellipsoid: a = (raw - off) * scale, |a| = 1 g
  fit_mag()          general ellipsoid:      m = SI * (raw - HI),     |m| = const
  sphere_coverage()  fraction of 3D directions covered during mag sweep
"""
from __future__ import annotations

import math
import numpy as np


def fit_accel(points):
    P = np.asarray(points, dtype=float)
    if P.ndim != 2 or P.shape[1] != 3 or len(P) < 6:
        raise ValueError("potřeba aspoň 6 poloh")
    D = np.column_stack([P[:, 0] ** 2, P[:, 1] ** 2, P[:, 2] ** 2, P[:, 0], P[:, 1], P[:, 2]])
    cond = float(np.linalg.cond(D))
    v, *_ = np.linalg.lstsq(D, np.ones(len(P)), rcond=None)
    a, b, c, d, e, f = v
    if min(a, b, c) <= 0:
        raise ValueError("polohy nepokrývají všechny osy — přidejte další")
    G = 1.0 + d * d / (4 * a) + e * e / (4 * b) + f * f / (4 * c)
    if G <= 0:
        raise ValueError("fit nevyšel — přidejte další polohy")
    off = np.array([-d / (2 * a), -e / (2 * b), -f / (2 * c)])
    scale = np.sqrt(np.array([a, b, c]) / G)
    cal = (P - off) * scale
    resid = np.linalg.norm(cal, axis=1) - 1.0
    return {
        "off": off,
        "scale": scale,
        "resid": resid,
        "resid_rms": float(np.sqrt(np.mean(resid ** 2))),
        "cond": cond,
    }


def fit_mag(points):
    P = np.asarray(points, dtype=float)
    if P.ndim != 2 or P.shape[1] != 3 or len(P) < 30:
        raise ValueError("málo vzorků (potřeba aspoň 30, ideálně stovky)")
    x, y, z = P[:, 0], P[:, 1], P[:, 2]
    D = np.column_stack([x * x, y * y, z * z, 2 * x * y, 2 * x * z, 2 * y * z, 2 * x, 2 * y, 2 * z])
    v, *_ = np.linalg.lstsq(D, np.ones(len(P)), rcond=None)
    A = np.array([[v[0], v[3], v[4]], [v[3], v[1], v[5]], [v[4], v[5], v[2]]])
    bvec = v[6:9]
    try:
        c = -np.linalg.solve(A, bvec)
    except np.linalg.LinAlgError:
        raise ValueError("fit nevyšel — otáčejte deskou do více směrů")
    k = 1.0 + c @ A @ c
    M = A / k
    w, V = np.linalg.eigh(M)
    if np.any(w <= 0):
        raise ValueError("data nepokrývají kouli — otáčejte deskou do všech směrů")
    W = V @ np.diag(np.sqrt(w)) @ V.T
    B = float(np.prod(w) ** (-1.0 / 6.0))
    soft = W * B
    cal = (P - c) @ soft.T
    r_after = np.linalg.norm(cal, axis=1)
    r_before = np.linalg.norm(P - P.mean(axis=0), axis=1)
    return {
        "hard": c,
        "soft": soft,
        "field": float(np.mean(r_after)),
        "resid_before": float(np.std(r_before) / max(np.mean(r_before), 1e-9)),
        "resid_after": float(np.std(r_after) / max(np.mean(r_after), 1e-9)),
    }


def sphere_coverage(points, center=None, n_dirs: int = 26, max_angle_deg: float = 30.0,
                    min_radius: float = 10.0) -> float:
    P = np.asarray(points, dtype=float)
    if len(P) < 3:
        return 0.0
    if center is None:
        try:
            center = fit_mag(P)["hard"] if len(P) >= 30 else None
        except ValueError:
            center = None
        if center is None:
            center = 0.5 * (P.max(axis=0) + P.min(axis=0))
    U = P - np.asarray(center, dtype=float)
    r = np.linalg.norm(U, axis=1)
    keep = r >= min_radius
    if keep.sum() < 3:
        return 0.0
    U = U[keep] / r[keep, None]
    i = np.arange(n_dirs) + 0.5
    phi = np.arccos(1 - 2 * i / n_dirs)
    th = math.pi * (1 + 5 ** 0.5) * i
    dirs = np.column_stack([np.cos(th) * np.sin(phi), np.sin(th) * np.sin(phi), np.cos(phi)])
    cosmax = math.cos(math.radians(max_angle_deg))
    hit = (U @ dirs.T).max(axis=0) >= cosmax
    return float(hit.mean())
