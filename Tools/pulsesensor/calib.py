"""Calibration math (host side).

Shaft angle
-----------
The shaft magnet sits next to the TMAG, so the measured (X, Z) field traces an offset,
rotated ellipse, and atan2 of it is not linear in the true angle. With the cord removed
the motor turns at constant speed, so the true angle is linear in time. Steps:

1. Fit an ellipse to (X, Z) and map it to the unit circle → raw phase φ.
2. Keep only the steady parts of each motor run. Ends (spin-up, braking): the time of a
   full turn (the same raw phase starts and ends it, so the distortion cancels) must match
   the run's trend within 0.25 %. Dips in the middle: after the fit, a step in the residual
   (mean over the turn after minus the turn before) > 1.5 deg splits the run there and the
   dip is dropped. Each steady piece gets its own line θ_lin(t) (+ a slow speed drift).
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


END_TOL = 0.0025         # run ends: a full turn within 0.25 % of the trend (spin-up, braking)
STEP_DEG = 1.5           # residual step (mean over the turn after - the turn before) that splits a piece
STEP_DROP_S = 0.25       # samples this close to a split are dropped (the dip itself)
MIN_PIECE_TURNS = 1.0    # shorter steady pieces are not used
QUAD_TURNS = 2.5         # pieces this long also fit a linear speed drift
MAX_SPLITS = 12


def _turn_periods(t: np.ndarray, s: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
    """s: unwrapped phase in the direction of motion. Time the shaft took for the full turn
    after (tf) and before (tb) each sample; NaN where the run holds no such turn. The same
    raw phase starts and ends each turn, so the sensor non-linearity cancels out."""
    sm = np.maximum.accumulate(s) + np.arange(len(s)) * 1e-12      # increasing, for interp
    tf = np.full(len(s), np.nan)
    tb = np.full(len(s), np.nan)
    up = s + 2 * np.pi
    ok = up <= sm[-1]
    tf[ok] = np.interp(up[ok], sm, t) - t[ok]
    dn = s - 2 * np.pi
    ok = dn >= sm[0]
    tb[ok] = t[ok] - np.interp(dn[ok], sm, t)
    return tf, tb


def _robust_line(tt: np.ndarray, v: np.ndarray, tol: float) -> np.ndarray | None:
    """Linear trend of turn periods v(tt). Spin-up, braking and dips only ever make a turn
    take longer, so the trend follows the fast side: longer turns are dropped as outliers."""
    ok = np.isfinite(v)
    tt, v = tt[ok], v[ok]
    if len(v) < 10:
        return None
    c = np.array([0.0, np.percentile(v, 20)])
    lim = 8 * tol
    for _ in range(8):                      # start loose, then tighten
        dev = v / np.polyval(c, tt) - 1
        keep = (dev < lim) & (dev > -max(lim, 4 * tol))
        if keep.sum() < 10:
            break
        c = np.polyfit(tt[keep], v[keep], 1)
        lim = max(tol, lim / 2)
    return c


def steady_ends(t: np.ndarray, phu: np.ndarray, tol: float = END_TOL) -> tuple[int, int] | None:
    """[start, end) of the steady part of one motor run: from the first sample whose next full
    turn took the time the run's trend expects, to the last whose previous turn did (the same
    raw phase starts and ends a turn, so the sensor distortion cancels). A slow linear drift
    of the speed is allowed (the fit models it)."""
    sgn = np.sign(phu[-1] - phu[0]) or 1.0
    tf, tb = _turn_periods(t, sgn * phu)
    c = _robust_line(np.r_[t + tf / 2, t - tb / 2], np.r_[tf, tb], tol)
    if c is None:
        return None
    ok_f = np.flatnonzero(np.isfinite(tf) & (np.abs(tf / np.polyval(c, t + np.nan_to_num(tf) / 2) - 1) < tol))
    ok_b = np.flatnonzero(np.isfinite(tb) & (np.abs(tb / np.polyval(c, t - np.nan_to_num(tb) / 2) - 1) < tol))
    if not len(ok_f) or not len(ok_b) or ok_b[-1] <= ok_f[0]:
        return None
    return int(ok_f[0]), int(ok_b[-1]) + 1


def _worst_step(t: np.ndarray, r: np.ndarray, turn_s: float) -> tuple[int, float]:
    """Index and size of the largest step of r: mean over the turn after minus the turn
    before (a full turn averages out what is left of the distortion)."""
    n = len(r)
    dt = np.median(np.diff(t))
    k = max(2, int(round(turn_s / dt)))
    kmin = max(2, int(round(0.3 / dt)))
    cs = np.r_[0.0, np.cumsum(r)]
    best, bj = 0.0, -1
    for j in range(kmin, n - kmin + 1):
        a, b = max(0, j - k), min(n, j + k)
        d = (cs[b] - cs[j]) / (b - j) - (cs[j] - cs[a]) / (j - a)
        if abs(d) > abs(best):
            best, bj = d, j
    return bj, best


def _fit_pieces(t, phi, pieces, harmonics):
    """Joint linear model: per piece true angle = offset + speed*t [+ drift*t^2], and
    phi_unwrapped = true angle - corr(phi). Returns the fit and the 256-point LUT."""
    rows_phu = [np.unwrap(phi[ii]) for _, ii in pieces]
    rows_t = [t[ii] - t[ii].mean() for _, ii in pieces]
    phu = np.concatenate(rows_phu)
    ph = np.concatenate([phi[ii] for _, ii in pieces])
    ts = np.concatenate(rows_t)
    pid = np.concatenate([np.full(len(ii), pi) for pi, (_, ii) in enumerate(pieces)])
    cols, speed_col = [], []
    for pi, r in enumerate(rows_phu):
        m = (pid == pi).astype(float)
        speed_col.append(len(cols) + 1)
        cols += [m, m * ts]
        if abs(r[-1] - r[0]) / (2 * np.pi) >= QUAD_TURNS:
            cols.append(m * ts ** 2)
    G = np.column_stack(cols)
    F = _fourier(ph, harmonics)
    coef, *_ = np.linalg.lstsq(np.hstack([G, -F]), phu, rcond=None)
    gc, fc = coef[:G.shape[1]], coef[G.shape[1]:]
    err = G @ gc - phu                      # = corr(phi) + residual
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
    return {"rows_phu": rows_phu, "rows_t": rows_t, "ph": ph, "pid": pid, "gc": gc, "fc": fc,
            "speed_col": speed_col, "err": err, "centers": centers, "lut": lut,
            "resid": err - _lut_eval(ph, centers, lut)}


def shaft_calibration(t: np.ndarray, x: np.ndarray, z: np.ndarray, seg: np.ndarray,
                      harmonics: int = HARMONICS) -> dict:
    """t in s (device time), x/z in mT, seg = segment id per sample (one id per motor run).
    Only the parts of each run where the shaft turns at a steady speed are used."""
    t, x, z, seg = (np.asarray(a, float) for a in (t, x, z, seg))
    segs = [s for s in np.unique(seg) if np.sum(seg == s) > 20]
    if not segs:
        raise ValueError("no usable segment")

    # 1. run ends: spin-up and braking from full-turn times (no distortion model needed)
    e = fit_ellipse(x, z)
    phi = ellipse_phase(x, z, e)
    pieces = []
    for s in segs:
        ii = np.flatnonzero(seg == s)
        se = steady_ends(t[ii], np.unwrap(phi[ii]))
        pieces.append((s, ii[se[0]:se[1]] if se else ii))
    used = np.zeros(len(t), bool)
    for _, ii in pieces:
        used[ii] = True
    e = fit_ellipse(x[used], z[used])       # no clusters from slow parts
    phi = ellipse_phase(x, z, e)

    # 2. speed dips: a step in the residual; split the piece there, drop the dip, fit again
    splits = 0
    while True:
        pieces = [(s, ii) for s, ii in pieces if abs(np.ptp(np.unwrap(phi[ii]))) / (2 * np.pi) >= MIN_PIECE_TURNS]
        for s in segs:
            if not any(ps == s for ps, _ in pieces):
                raise ValueError(f"segment {int(s)}: the shaft never turned at a steady speed for a full turn "
                                 "(cord removed? duty high enough? run longer)")
        f = _fit_pieces(t, phi, pieces, harmonics)
        if splits >= MAX_SPLITS:
            break
        worst = (0.0, -1, -1)
        for pi, (_, ii) in enumerate(pieces):
            r = np.degrees(f["resid"][f["pid"] == pi])
            turn_s = 2 * np.pi / max(abs(f["gc"][f["speed_col"][pi]]), 1e-6)
            j, d = _worst_step(t[ii], r, turn_s)
            if j >= 0 and abs(d) > abs(worst[0]):
                worst = (d, pi, j)
        if abs(worst[0]) < STEP_DEG:
            break
        _, pi, j = worst
        s, ii = pieces[pi]
        tj = t[ii[j]]
        pieces[pi:pi + 1] = [(s, ii[t[ii] < tj - STEP_DROP_S]), (s, ii[t[ii] > tj + STEP_DROP_S])]
        pieces = [(s, ii) for s, ii in pieces if len(ii) > 20]
        splits += 1
    used[:] = False
    for _, ii in pieces:
        used[ii] = True

    rows_phu, rows_t, pid, gc = f["rows_phu"], f["rows_t"], f["pid"], f["gc"]
    seg_info = []
    for s in segs:
        idx = [pi for pi, (ps, _) in enumerate(pieces) if ps == s]
        turns = sum((rows_phu[pi][-1] - rows_phu[pi][0]) / (2 * np.pi) for pi in idx)
        durs = [rows_t[pi][-1] - rows_t[pi][0] for pi in idx]
        dur = sum(durs)
        w = sum(gc[f["speed_col"][pi]] * dp for pi, dp in zip(idx, durs)) / dur if dur else 0.0
        d = np.concatenate([np.diff(rows_phu[pi]) for pi in idx])
        sm = seg == s
        seg_info.append({"segment": int(s), "turns": float(turns), "speed_rps": float(w / (2 * np.pi)),
                         "backward_steps": float(np.mean(np.sign(d) != np.sign(turns))) if len(d) else 0.0,
                         "used_s": float(dur), "run_s": float(np.ptp(t[sm])), "pieces": len(idx),
                         "used_fraction": float(np.isin(pid, idx).sum() / sm.sum())})
    for si in seg_info:
        if abs(si["turns"]) < 1.0:
            raise ValueError(f"segment {si['segment']}: only {si['turns']:.2f} turns - the shaft must turn "
                             "freely for several turns (cord removed? duty high enough? run longer)")
        if si["backward_steps"] > 0.3:
            raise ValueError(f"segment {si['segment']}: angle not monotonic ({si['backward_steps']:.0%} "
                             "backward steps) - magnet/sensor geometry or noise problem")

    raw_dev, resid = f["err"], f["resid"]
    return {
        "type": "shaft",
        "ellipse": e,
        "harmonics": harmonics,
        "fourier": f["fc"].tolist(),
        "lut_phi_rad": f["centers"].tolist(),
        "lut_corr_deg": np.degrees(f["lut"]).tolist(),
        "segments": seg_info,
        "nonlinearity_pp_deg": float(np.degrees(np.ptp(raw_dev))),
        "residual_rms_deg": float(np.degrees(np.sqrt(np.mean(resid ** 2)))),
        "residual_pp_deg": float(np.degrees(np.ptp(resid))),
        "splits": splits,
        # arrays for plotting (not needed by the firmware); _used is per input sample
        "_used": used, "_phi": f["ph"], "_err_deg": np.degrees(raw_dev), "_resid_deg": np.degrees(resid),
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

    # Top (x = 0) = where the platform starts to move. Anything before is cord slack
    # being taken up (shaft turns, platform does not) and would give a flat table start.
    order = np.argsort(cord_mm)
    edges = np.linspace(cord_mm.min(), cord_mm.max(), 61)
    idx = np.clip(np.digitize(cord_mm[order], edges) - 1, 0, 59)
    cnt = np.bincount(idx, minlength=60)
    bmean = np.bincount(idx, weights=s[order], minlength=60) / np.maximum(cnt, 1)
    centers = (edges[:-1] + edges[1:]) / 2
    ok = cnt > 0
    bm, bc = bmean[ok], centers[ok]
    knee = 0.0
    if len(bm) >= 4:
        d = np.diff(bm) / np.diff(bc)                  # local slope (signal increases with cord)
        med = np.median(d[d > 0]) if np.any(d > 0) else 0.0
        flat = 0
        while flat < len(d) // 2 and d[flat] < 0.2 * med:
            flat += 1                                  # leading bins where the platform does not follow
        if flat:
            knee = float((bc[flat] + bc[flat - 1]) / 2)
    if knee > 0:
        keep = cord_mm >= knee
        theta_deg, B, md, s = theta_deg[keep], B[keep], md[keep], s[keep]
        cord_mm = cord_mm[keep] - knee
        th0 += np.degrees(knee / SPOOL_RADIUS_MM)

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
        "slack_trimmed_mm": knee,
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


# ----------------------------------------------------------------------------- force
FT_MAX = 16          # points per force table in the firmware
P_CONTACT_HPA = 2.0  # steps below this pressure have no contact: not used for the fit


def _force_quadratic(p: np.ndarray, f: np.ndarray, up: np.ndarray, n_max: int = FT_MAX) -> dict | None:
    """Pressure -> force: F = a*p + b*p^2 through (0, 0), least squares on the steps with
    contact, pressing and releasing together. Steps without contact are left out: the
    no-contact force is 0 by definition (zeroed pressure = 0 N), whatever the scale drifts to.

    Sampled into the firmware table (straight lines between points): one point below zero on
    the tangent F = a*p, so a zero that drifts negative (temperature) gives a small negative
    force instead of a flat 0 that would cut the pulse; then (0, 0) and the curve up to the
    highest pressure measured. The firmware extends the end segments in straight lines.
    Falls back to a line through 0 if the parabola would not rise over the whole range."""
    ok = np.isfinite(p) & np.isfinite(f) & (p > P_CONTACT_HPA)
    if ok.sum() < 3 or np.ptp(f[ok]) < 0.2:
        return None
    pc, fc = p[ok], f[ok]
    pmax = float(pc.max())
    a, b = np.linalg.lstsq(np.c_[pc, pc ** 2], fc, rcond=None)[0]
    model = "quadratic"
    if not (a > 0 and a + 2 * b * pmax > 0):            # must rise from 0 to the top of the range
        a, b, model = float(np.sum(pc * fc) / np.sum(pc * pc)), 0.0, "linear"
    curve = lambda x: a * x + b * x * x
    tx = np.r_[-0.1 * pmax, 0.0, np.linspace(0, pmax, n_max - 1)[1:]]
    tf = np.r_[-0.1 * pmax * a, 0.0, curve(tx[2:])]
    rms = float(np.sqrt(np.mean((curve(pc) - fc) ** 2)))
    # hysteresis: at the same pressure, force pressing vs releasing (measured points)
    hyst = None
    u, d = up[ok], ~up[ok]
    if u.sum() >= 2 and d.sum() >= 2:
        lo, hi = max(pc[u].min(), pc[d].min()), min(pc[u].max(), pc[d].max())
        if hi > lo:
            g = np.linspace(lo, hi, 20)
            fu = np.interp(g, np.sort(pc[u]), fc[u][np.argsort(pc[u])])
            fd = np.interp(g, np.sort(pc[d]), fc[d][np.argsort(pc[d])])
            hyst = float(np.max(np.abs(fu - fd)))
    return {"x": tx.tolist(), "N": tf.tolist(), "model": model, "a": float(a), "b": float(b),
            "rms_N": rms, "max_err_N": float(np.max(np.abs(curve(pc) - fc))), "hysteresis_N": hyst,
            "sensitivity": float(a), "points_used": int(ok.sum())}


def force_calibration(p_hpa, stretch_mm, force_n, going_up) -> dict:
    """Scale calibration. Per step: mean pressure DC (hPa, rel. to unloaded), mean stretch
    x_shaft - x_plat (mm, NaN if positions unavailable), scale force (N), direction.
    Force comes from the pressure only. The stretch is no force estimate (friction in the
    cord path: ~1 N apart pressing vs releasing on rev 1); it gives the breakaway threshold."""
    p = np.asarray(p_hpa, float)
    st = np.asarray(stretch_mm, float)
    f = np.asarray(force_n, float)
    up = np.asarray(going_up, bool)
    res = {"type": "force", "points": int(len(f)), "f_max_N": float(f.max()) if len(f) else 0.0}

    res["from_pressure"] = _force_quadratic(p, f, up)
    res["_contact"] = np.isfinite(p) & (p > P_CONTACT_HPA)
    if np.isfinite(st).any():
        res["max_stretch_mm"] = float(np.nanmax(st))
        res["suggested_brk_mm"] = float(np.nanmax(st) * 1.5 + 0.3)     # breakaway above normal stretch
    res["_p"], res["_s"], res["_f"], res["_up"] = p, st, f, up
    return res


# ----------------------------------------------------------------------------- pulse
def bandpass(y: np.ndarray, fs: float, lo: float = 0.5, hi: float = 12.0) -> np.ndarray:
    """Zero-phase FFT band-pass (adequate for analysis windows of a few seconds)."""
    y = np.asarray(y, float)
    n = len(y)
    if n < 8:
        return y - y.mean()
    t = np.arange(n)
    y = y - np.polyval(np.polyfit(t, y, 1), t)                  # remove trend (creep)
    Y = np.fft.rfft(y)
    fr = np.fft.rfftfreq(n, 1 / fs)
    Y[(fr < lo) | (fr > hi)] = 0
    return np.fft.irfft(Y, n)


def heart_rate_bpm(y: np.ndarray, fs: float) -> float | None:
    y = bandpass(y, fs, 0.6, 8.0)
    if np.std(y) == 0:
        return None
    ac = np.correlate(y, y, "full")[len(y) - 1:]
    lo, hi = int(fs * 60 / 180), int(fs * 60 / 40)              # 40..180 bpm
    if hi >= len(ac):
        return None
    k = lo + int(np.argmax(ac[lo:hi]))
    return 60.0 * fs / k


def pulse_metrics(p_hpa: np.ndarray, fs: float) -> dict:
    """Amplitude of the arterial component: robust p-p (95th - 5th percentile) of the
    band-passed signal, in Pa; DC in hPa."""
    ac = bandpass(p_hpa, fs)
    return {"amp_Pa": float((np.percentile(ac, 95) - np.percentile(ac, 5)) * 100.0),
            "dc_hPa": float(np.mean(p_hpa)), "hr_bpm": heart_rate_bpm(p_hpa, fs)}
