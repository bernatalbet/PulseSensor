"""End-to-end calibration runs against the simulated device (~40 s, real time)."""
import os
import sys
import math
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


_SHAFT = None


def _shaft():
    """Shaft calibration on the simulator (cord removed), computed once."""
    global _SHAFT
    if _SHAFT is None:
        dev = SimDevice(cord=False)
        try:
            _SHAFT = calib.to_json(_runner(dev).run_shaft("A", duty=60, seconds=6, both=True))
        finally:
            dev.close()
    return _SHAFT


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

    # 2. platform, cord attached; the arm does not rise by itself (A/B on rev 1) and
    #    the shaft friction depends on the angle
    for sticky, friction in ((False, False), (True, True)):
        dev = SimDevice(cord=True, tension_sign=-1, sticky_arm=sticky, friction=friction)
        try:
            p = _runner(dev).run_platform("A", duty=40, tension_sign=-1, shaft_cal=shaft)
            cord_end = dev._cord(0)
        finally:
            dev.close()
        print(f"platform (sticky={sticky}, friction={friction}):",
              {k: p[k] for k in ("travel_mm", "travel_deg", "sensitivity_mT_per_mm", "monotonic_fraction")},
              f"cord at the end {cord_end:+.2f} mm")
        assert abs(p["travel_mm"] - 6.4) < 0.5, p["travel_mm"]
        assert p["monotonic_fraction"] > 0.9
        assert abs(cord_end) < 0.3, cord_end          # released exactly what was wound: no slack


def test_wrong_sign_aborts_before_much_slack():
    """Tension given the wrong way round: the take-up unwinds (slack, arm still) and must stop
    within its cap instead of spinning on (the cord would slip off the spool)."""
    dev = SimDevice(cord=True, tension_sign=-1)
    try:
        try:
            _runner(dev).run_platform("A", duty=40, tension_sign=+1, shaft_cal=_shaft())
        except RuntimeError as e:
            print("aborted as expected:", e)
        else:
            raise AssertionError("wrong tension direction was not detected")
        unwound = -dev._cord(0) / 2.0 * 180 / math.pi      # cord mm -> shaft deg (r = 2 mm)
        print(f"released {unwound:.0f} deg before the abort")
        assert unwound < 75, unwound
    finally:
        dev.close()


def test_tension_sign_required():
    dev = SimDevice(cord=True)
    try:
        _runner(dev).run_platform("A", 40, None, {"dummy": 1})
    except ValueError:
        pass
    else:
        raise AssertionError("tension sign must be given")
    finally:
        dev.close()


if __name__ == "__main__":
    test_tension_sign_required()
    test_wrong_sign_aborts_before_much_slack()
    test_shaft_then_platform()
    print("ok")
