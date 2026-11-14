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


def test_platform():
    theta = np.r_[np.linspace(0, 183, 400), np.linspace(183, 0, 400)]
    mm = np.radians(theta) * 2
    B = np.column_stack([3 + 0.8 * mm + 0.03 * mm ** 2, 1 - 0.2 * mm, 0.5 * mm]) + RNG.normal(0, 0.01, (800, 3))
    B[400:] += np.array([0.04, -0.01, 0.02])
    p = calib.platform_calibration(theta, B, np.r_[np.ones(400, bool), np.zeros(400, bool)])
    assert abs(p["travel_mm"] - 6.39) < 0.02
    assert p["monotonic_fraction"] > 0.95
    assert p["hysteresis_mm"] < 0.2


if __name__ == "__main__":
    for name, fn in list(globals().items()):
        if name.startswith("test_"):
            fn()
            print("ok", name)
