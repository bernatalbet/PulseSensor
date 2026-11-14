"""Calibration math (host side).

Shaft angle
-----------
The shaft magnet sits next to the TMAG, so the measured (X, Z) field traces an offset,
rotated ellipse, and atan2 of it is not linear in the true angle. With the cord removed
the motor turns at constant speed, so the true angle is linear in time. Steps:

1. Fit an ellipse to (X, Z) and map it to the unit circle → raw phase φ.
2. Per constant-speed segment, fit φ_unwrapped(t) with a line → θ_lin(t).
   Speeds, offsets and the non-linearity are fitted jointly (linear least squares),
   so a non-integer number of turns does not bias the speed.
3. Error e = θ_lin − φ is a function of φ only (the sensor non-linearity). It is averaged
   over all turns into a 256-bin table (handles sharp distortions better than a Fourier
   series).
4. Corrected angle θ = φ + corr(φ). Store the ellipse + the 256-point LUT.

Platform
--------
With the cord assembled, sweep the stroke slowly. Record platform field B (X, Y, Z) vs the
(calibrated) shaft angle. The height signal is B projected on its main direction of
change; cord travel = Δθ · r_spool.
"""
from __future__ import annotations

import math

import numpy as np

SPOOL_RADIUS_MM = 2.0
LUT_POINTS = 256
HARMONICS = 8


# ----------------------------------------------------------------------------- ellipse
def fit_ellipse(x: np.ndarray, z: np.ndarray) -> dict:
    """Direct least-squares ellipse fit (Fitzgibbon). Returns center, semi-axes, rotation."""
    x = np.asarray(x, float)
    z = np.asarray(z, float)
    mx, mz = x.mean(), z.mean()
    sx = x.std() or 1.0
    sz = z.std() or 1.0
    xn, zn = (x - mx) / sx, (z - mz) / sz          # normalize for conditioning
    D1 = np.column_stack([xn * xn, xn * zn, zn * zn])
    D2 = np.column_stack([xn, zn, np.ones_like(xn)])
    S1, S2, S3 = D1.T @ D1, D1.T @ D2, D2.T @ D2
    T = -np.linalg.solve(S3, S2.T)
    M = S1 + S2 @ T
    C1 = np.array([[0, 0, 2], [0, -1, 0], [2, 0, 0]], float)
    M = np.linalg.solve(C1, M)
    w, v = np.linalg.eig(M)
    v = np.real(v)
    cond = 4 * v[0] * v[2] - v[1] ** 2
    idx = np.where(cond > 0)[0]
    if len(idx) == 0:
        raise ValueError("ellipse fit failed (data not elliptic: too few turns or too noisy?)")
    a1 = v[:, idx[0]]
    A, B, C, Dd, E, F = np.concatenate([a1, T @ a1])
    # back to original coordinates
    A, B, C = A / sx**2, B / (sx * sz), C / sz**2
    Dd, E = Dd / sx, E / sz
    # (x', z') = ((x-mx), (z-mz)):  A x'^2 + B x'z' + C z'^2 + D x' + E z' + F = 0
    den = B * B - 4 * A * C
    xc = (2 * C * Dd - B * E) / den
    zc = (2 * A * E - B * Dd) / den
    # value at center
    Fc = A * xc * xc + B * xc * zc + C * zc * zc + Dd * xc + E * zc + F
    rot = 0.5 * math.atan2(B, A - C)
    cos, sin = math.cos(rot), math.sin(rot)
    Ap = A * cos * cos + B * cos * sin + C * sin * sin
    Cp = A * sin * sin - B * cos * sin + C * cos * cos
    a = math.sqrt(-Fc / Ap)
    b = math.sqrt(-Fc / Cp)
    return {"xc": float(xc + mx), "zc": float(zc + mz), "a": float(a), "b": float(b), "rot": float(rot)}


def ellipse_points(e: dict, n: int = 200) -> tuple[np.ndarray, np.ndarray]:
    t = np.linspace(0, 2 * np.pi, n)
    cos, sin = math.cos(e["rot"]), math.sin(e["rot"])
    u, w = e["a"] * np.cos(t), e["b"] * np.sin(t)
    return e["xc"] + u * cos - w * sin, e["zc"] + u * sin + w * cos


def ellipse_phase(x, z, e: dict) -> np.ndarray:
    """Raw phase φ (rad, wrapped) of points after mapping the ellipse to a unit circle."""
    cos, sin = math.cos(e["rot"]), math.sin(e["rot"])
    dx, dz = np.asarray(x, float) - e["xc"], np.asarray(z, float) - e["zc"]
    u = (dx * cos + dz * sin) / e["a"]
    w = (-dx * sin + dz * cos) / e["b"]
    return np.arctan2(w, u)


# ----------------------------------------------------------------------------- shaft
def _fourier(phi: np.ndarray, k: int) -> np.ndarray:
    cols = []
    for h in range(1, k + 1):
        cols += [np.cos(h * phi), np.sin(h * phi)]
    return np.column_stack(cols)


def shaft_calibration(t: np.ndarray, x: np.ndarray, z: np.ndarray, seg: np.ndarray,
                      harmonics: int = HARMONICS) -> dict:
    """t in s, x/z in mT, seg = segment id per sample (one id per constant-speed run)."""
    t, x, z, seg = (np.asarray(a) for a in (t, x, z, seg))
    e = fit_ellipse(x, z)
    phi = ellipse_phase(x, z, e)

    segs = [s for s in np.unique(seg) if np.sum(seg == s) > 20]
    if not segs:
        raise ValueError("no usable segment")
    rows_phu, rows_phi, rows_t, rows_seg = [], [], [], []
    for si, s in enumerate(segs):
        m = seg == s
        rows_phu.append(np.unwrap(phi[m]))
        rows_phi.append(phi[m])
        rows_t.append(t[m] - t[m][0])
        rows_seg.append(np.full(m.sum(), si))
    phu = np.concatenate(rows_phu)
    ph = np.concatenate(rows_phi)
    ts = np.concatenate(rows_t)
    sid = np.concatenate(rows_seg)

    # Joint linear model (true angle linear in time per segment):
    #   phi_unwrapped = w_s * t + c_s - corr(phi),   corr(phi) = F(phi) @ fc
    ns = len(segs)
    F = _fourier(ph, harmonics)
    W = np.zeros((len(ph), ns))
    W[np.arange(len(ph)), sid] = ts
    O = np.zeros((len(ph), ns))
    O[np.arange(len(ph)), sid] = 1.0
    coef, *_ = np.linalg.lstsq(np.hstack([W, O, -F]), phu, rcond=None)
    w, c, fc = coef[:ns], coef[ns:2 * ns], coef[2 * ns:]
    theta_lin = W @ w + O @ c
    err = theta_lin - phu                    # = corr(phi) + residual
    resid = err - F @ fc

    seg_info = []
    for si, s in enumerate(segs):
        m = sid == si
        d = np.diff(phu[m])
        seg_info.append({"segment": int(s), "turns": float((phu[m][-1] - phu[m][0]) / (2 * np.pi)),
                         "speed_rps": float(w[si] / (2 * np.pi)),
                         "backward_steps": float(np.mean(np.sign(d) != np.sign(w[si]))) if len(d) else 0.0})
    for si in seg_info:
        if abs(si["turns"]) < 1.0:
            raise ValueError(f"segment {si['segment']}: only {si['turns']:.2f} turns - the shaft must turn "
                             "freely for several turns (cord removed? duty high enough? run longer)")
        if si["backward_steps"] > 0.3:
            raise ValueError(f"segment {si['segment']}: angle not monotonic ({si['backward_steps']:.0%} "
                             "backward steps) - magnet/sensor geometry or noise problem")

    # Table: circular bin average of err over phi, gaps interpolated, light smoothing
    grid = np.linspace(-np.pi, np.pi, LUT_POINTS, endpoint=False)
    width = 2 * np.pi / LUT_POINTS
    idx = np.floor((ph + np.pi) / width).astype(int) % LUT_POINTS
    sums = np.bincount(idx, weights=err, minlength=LUT_POINTS)
    cnt = np.bincount(idx, minlength=LUT_POINTS)
    centers = grid + width / 2
    have = cnt > 0
    if have.sum() < LUT_POINTS // 2:
        raise ValueError("not enough angle coverage (run more turns)")
    lut = np.interp(centers, centers[have], sums[have] / cnt[have], period=2 * np.pi)
    lut = (np.roll(lut, 1) + 2 * lut + np.roll(lut, -1)) / 4
    resid = err - _lut_eval(ph, centers, lut)
    raw_dev = err                                       # non-linearity before correction
    return {
        "type": "shaft",
        "ellipse": e,
        "harmonics": harmonics,
        "fourier": fc.tolist(),
        "lut_phi_rad": centers.tolist(),
        "lut_corr_deg": np.degrees(lut).tolist(),
        "segments": seg_info,
        "nonlinearity_pp_deg": float(np.degrees(np.ptp(raw_dev))),
        "residual_rms_deg": float(np.degrees(np.sqrt(np.mean(resid ** 2)))),
        "residual_pp_deg": float(np.degrees(np.ptp(resid))),
        # arrays for plotting (not needed by the firmware)
        "_phi": ph, "_err_deg": np.degrees(raw_dev), "_resid_deg": np.degrees(resid),
    }


def _lut_eval(phi, centers, lut_rad):
    return np.interp(phi, centers, lut_rad, period=2 * np.pi)


def apply_shaft(x, z, cal: dict) -> np.ndarray:
    """Corrected shaft angle (rad, wrapped to -pi..pi)."""
    phi = ellipse_phase(x, z, cal["ellipse"])
    corr = _lut_eval(phi, np.asarray(cal["lut_phi_rad"]), np.radians(cal["lut_corr_deg"]))
    return np.angle(np.exp(1j * (phi + corr)))


# ----------------------------------------------------------------------------- platform
def platform_calibration(theta_deg: np.ndarray, B: np.ndarray, moving_down: np.ndarray) -> dict:
    """theta_deg: unwrapped shaft angle; B: (n,3) platform field mT; moving_down: bool per sample."""
    theta_deg = np.asarray(theta_deg, float)
    B = np.asarray(B, float)
    md = np.asarray(moving_down, bool)
    # main direction of change of B
    Bc = B - B.mean(axis=0)
    _, _, vt = np.linalg.svd(Bc, full_matrices=False)
    axis = vt[0]
    s = Bc @ axis
    if np.corrcoef(theta_deg, s)[0, 1] < 0:      # make s increase with tension
        axis, s = -axis, -s
    th0 = theta_deg.min()
    cord_mm = np.radians(theta_deg - th0) * SPOOL_RADIUS_MM

    # monotonicity and hysteresis on a common grid
    grid = np.linspace(cord_mm.min(), cord_mm.max(), 50)

    def curve(mask):
        if mask.sum() < 10:
            return None
        o = np.argsort(cord_mm[mask])
        return np.interp(grid, cord_mm[mask][o], s[mask][o])

    down, up = curve(md), curve(~md)
    both = [c for c in (down, up) if c is not None]
    mean_curve = np.mean(both, axis=0) if both else np.interp(grid, np.sort(cord_mm), s[np.argsort(cord_mm)])
    slope = np.diff(mean_curve)
    monotonic = float(np.mean(slope > 0)) if len(slope) else 0.0
    sens = (mean_curve[-1] - mean_curve[0]) / (grid[-1] - grid[0] or 1.0)   # mT per mm
    hyst_mm = float(np.max(np.abs(down - up)) / abs(sens)) if (down is not None and up is not None and sens) else None
    return {
        "type": "platform",
        "axis": axis.tolist(),
        "center_mT": B.mean(axis=0).tolist(),
        "theta0_deg": float(th0),
        "travel_mm": float(cord_mm.max() - cord_mm.min()),
        "travel_deg": float(theta_deg.max() - th0),
        "table_cord_mm": grid.tolist(),
        "table_signal_mT": mean_curve.tolist(),
        "sensitivity_mT_per_mm": float(sens),
        "monotonic_fraction": monotonic,
        "hysteresis_mm": hyst_mm,
        "_cord_mm": cord_mm, "_s": s, "_down": md, "_B": B,
    }


def to_json(res: dict) -> dict:
    """Drop the plotting arrays (keys starting with '_')."""
    return {k: v for k, v in res.items() if not k.startswith("_")}
