"""Synthetic tests for the calibration math: python -m pytest Tools/tests  (or run directly)."""
import math
import os
import sys

import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))
from pulsesensor import calib  # noqa: E402

RNG = np.random.default_rng(1)


def _sensor(th, noise=0.05):
    """Off-axis magnet: distorted phase on a rotated, offset ellipse (mT)."""
    ph = th + 0.25 * np.sin(2 * th) + 0.1 * np.cos(3 * th)
    u, w = 12 * np.cos(ph), 5 * np.sin(ph)
    r = 0.6
    x = 30 + u * math.cos(r) - w * math.sin(r) + RNG.normal(0, noise, len(th))
    z = -8 + u * math.sin(r) + w * math.cos(r) + RNG.normal(0, noise, len(th))
    return x, z


def _shaft_run():
    t1 = np.arange(0, 8, 0.005)
    th1 = 2 * np.pi * 0.45 * t1 + 0.3
    t2 = np.arange(9, 17, 0.005)
    th2 = th1[-1] - 2 * np.pi * 0.40 * (t2 - 9)
    x1, z1 = _sensor(th1)
    x2, z2 = _sensor(th2)
    seg = np.r_[np.zeros(len(t1)), np.ones(len(t2))]
    return np.r_[t1, t2], np.r_[x1, x2], np.r_[z1, z2], seg, np.r_[th1, th2]


def test_ellipse_fit():
    t, x, z, seg, th = _shaft_run()
    e = calib.fit_ellipse(x, z)
    assert abs(e["xc"] - 30) < 0.05 and abs(e["zc"] + 8) < 0.05
    assert abs(e["a"] - 12) < 0.05 and abs(e["b"] - 5) < 0.05
    assert abs(e["rot"] - 0.6) < 0.01


def test_shaft_correction_tracks_truth():
    t, x, z, seg, th = _shaft_run()
    r = calib.shaft_calibration(t, x, z, seg)
    assert r["nonlinearity_pp_deg"] > 20             # the distortion is really there
    assert r["residual_rms_deg"] < 1.0
    assert abs(r["segments"][0]["speed_rps"] - 0.45) < 0.005
    assert abs(r["segments"][1]["speed_rps"] + 0.40) < 0.005
    est = np.unwrap(calib.apply_shaft(x, z, r))
    d = np.degrees(est - th)
    d -= d.mean()
    assert d.std() < 1.0, d.std()                    # from ~40 deg pp down to noise level
    smooth = np.convolve(d, np.ones(21) / 21, "same")[50:-50]
    assert np.ptp(smooth) < 3.0, np.ptp(smooth)      # systematic error


def _shaft_run_real():
    """As on the bench: each run starts from rest (spin-up, tau 0.35 s), the speed drifts
    2 % over a run, the forward run has a short dip (friction spot), both runs brake."""
    dt = 0.005
    runs, th0, tt0 = [], 0.3, 0.0
    for w0, dip in ((0.53, True), (-0.53, False)):
        t = np.arange(0, 8, dt)
        w = w0 * (1 - np.exp(-t / 0.35)) * (1 + 0.02 * t / 8)
        w[t > 7.6] *= np.exp(-(t[t > 7.6] - 7.6) / 0.05)            # brake
        if dip:
            w *= 1 - 0.25 * np.exp(-((t - 4.0) / 0.12) ** 2)
        th = th0 + np.cumsum(2 * np.pi * w) * dt
        runs.append((tt0 + t, th))
        th0, tt0 = th[-1], tt0 + 9
    x1, z1 = _sensor(runs[0][1])
    x2, z2 = _sensor(runs[1][1])
    seg = np.r_[np.zeros(len(x1)), np.ones(len(x2))]
    return (np.r_[runs[0][0], runs[1][0]], np.r_[x1, x2], np.r_[z1, z2], seg, np.r_[runs[0][1], runs[1][1]])


def test_shaft_unsteady_parts_dropped():
    t, x, z, seg, th = _shaft_run_real()
    r = calib.shaft_calibration(t, x, z, seg)
    res = np.asarray(r["_resid_deg"])
    smooth = np.convolve(res, np.ones(21) / 21, "valid")
    assert np.ptp(smooth) < 3.0, np.ptp(smooth)                       # no transient strand
    s0, s1 = r["segments"]
    assert s0["pieces"] == 2 and s1["pieces"] == 1, (s0, s1)          # split at the dip
    assert abs(s0["speed_rps"] - 0.53) < 0.01 and abs(s1["speed_rps"] + 0.53) < 0.01, (s0, s1)
    used = r["_used"]
    assert not used[(seg == 0) & (t < 0.9)].any()                     # spin-up dropped
    assert not used[(seg == 0) & (abs(t - 4.0) < 0.15)].any()         # the dip dropped
    assert not used[(seg == 0) & (t > 7.65)].any()                    # braking dropped
    assert used[(seg == 0) & (t > 1.5) & (t < 3.5)].all() and used[(seg == 1) & (t > 11) & (t < 16.5)].all()
    est = np.unwrap(calib.apply_shaft(x[used], z[used], r))
    d = np.degrees(est - th[used])
    for s in (0, 1):                                                  # vs truth, per run
        m = seg[used] == s
        dd = np.convolve(d[m] - np.median(d[m]), np.ones(21) / 21, "valid")
        assert np.max(np.abs(dd)) < 1.5, np.max(np.abs(dd))


def test_platform():
    theta = np.r_[np.linspace(0, 183, 400), np.linspace(183, 0, 400)]
    mm = np.radians(theta) * 2
    B = np.column_stack([3 + 0.8 * mm + 0.03 * mm ** 2, 1 - 0.2 * mm, 0.5 * mm]) + RNG.normal(0, 0.01, (800, 3))
    B[400:] += np.array([0.04, -0.01, 0.02])
    p = calib.platform_calibration(theta, B, np.r_[np.ones(400, bool), np.zeros(400, bool)])
    assert abs(p["travel_mm"] - 6.39) < 0.02
    assert p["monotonic_fraction"] > 0.95
    assert p["hysteresis_mm"] < 0.2


def test_force_quadratic_through_zero():
    """Pressure -> force: quadratic through (0, 0), only the steps with contact; the scale
    drifting during the steps without contact must not shift it (bench, Dec 2026)."""
    a, b = 0.0057, 6.7e-6
    p_up = np.r_[np.zeros(10), np.linspace(2.5, 375, 17)]
    p_dn = np.r_[np.linspace(345, 4.5, 16), np.full(12, -0.6)]
    p = np.r_[p_up, p_dn]
    f = a * p + b * p * p
    f[p <= 2] = np.r_[np.linspace(0, 0.015, 10), np.linspace(0.03, 0.09, 12)]     # drift, no contact
    up = np.r_[np.ones(len(p_up), bool), np.zeros(len(p_dn), bool)]
    res = calib.force_calibration(p, np.full(len(p), 0.1), f, up)
    t = res["from_pressure"]
    assert t["model"] == "quadratic" and abs(t["a"] - a) < 2e-4 and abs(t["b"] - b) < 1e-6, t
    assert t["points_used"] == 33 and t["rms_N"] < 0.005
    x, n = np.asarray(t["x"]), np.asarray(t["N"])
    assert len(x) <= calib.FT_MAX and np.all(np.diff(x) > 0) and np.all(np.diff(n) > 0)
    assert x[1] == 0 and n[1] == 0                                   # (0, 0) in the table
    assert x[0] < 0 and abs(n[0] / x[0] - t["a"]) < 1e-9             # below 0: tangent, negative force
    g = np.linspace(0, 375, 200)                                     # piecewise lines vs the curve
    assert np.max(np.abs(np.interp(g, x, n) - (t["a"] * g + t["b"] * g * g))) < 0.003
    # a parabola that would turn down inside the range: straight line through 0 instead
    f2 = 0.01 * p - 2.5e-5 * p * p
    t2 = calib.force_calibration(p, np.full(len(p), 0.1), f2, up)["from_pressure"]
    assert t2["model"] == "linear" and t2["b"] == 0 and np.all(np.diff(t2["N"]) > 0)


if __name__ == "__main__":
    for name, fn in list(globals().items()):
        if name.startswith("test_"):
            fn()
            print("ok", name)
