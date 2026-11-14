"""End-to-end calibration runs against the simulated device (~40 s, real time)."""
import os
import sys
import threading

import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))
sys.path.insert(0, os.path.dirname(__file__))
from pulsesensor import calib, calrun  # noqa: E402
from sim_device import SimDevice       # noqa: E402


def _runner(dev):
    coll = calrun.Collector()
    dev.on_sample = coll
    return calrun.Runner(dev, coll, print, threading.Event())


def test_shaft_then_platform():
    # 1. shaft, cord removed
    dev = SimDevice(cord=False)
    try:
        res = _runner(dev).run_shaft("A", duty=60, seconds=6, both=True)
    finally:
        dev.close()
    print("shaft:", {k: res[k] for k in ("nonlinearity_pp_deg", "residual_rms_deg")}, res["segments"])
    assert res["residual_rms_deg"] < 1.5
    assert all(abs(s["turns"]) > 2 for s in res["segments"])
    shaft = calib.to_json(res)

    # 2. platform, cord attached, tension = negative duty (auto-detected)
    dev = SimDevice(cord=True, tension_sign=-1)
    try:
        p = _runner(dev).run_platform("A", duty=40, step_ms=150, max_steps=80,
                                      tension_sign=None, shaft_cal=shaft)
    finally:
        dev.close()
    print("platform:", {k: p[k] for k in ("tension_sign", "travel_mm", "travel_deg",
                                          "sensitivity_mT_per_mm", "monotonic_fraction", "hysteresis_mm")})
    assert p["tension_sign"] == -1
    assert abs(p["travel_mm"] - 6.4) < 0.5, p["travel_mm"]
    assert p["monotonic_fraction"] > 0.9


if __name__ == "__main__":
    test_shaft_then_platform()
    print("ok")
