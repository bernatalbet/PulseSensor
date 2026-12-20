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


def test_rev1_polarity_table_not_mirrored():
    """Rev 1: a positive duty turns the calibrated shaft angle backwards (all three shaft runs,
    2026-12-12). The platform table must still put x = 0 at the top (strongest arm field)."""
    dev = SimDevice(cord=False, motor_dir=-1)
    try:
        shaft = calib.to_json(_runner(dev).run_shaft("A", duty=60, seconds=6, both=True))
    finally:
        dev.close()
    assert calrun.motor_dir(shaft) == -1
    dev = SimDevice(cord=True, tension_sign=-1, motor_dir=-1)
    try:
        p = _runner(dev).run_platform("A", duty=40, tension_sign=-1, shaft_cal=shaft)
        cord_end = dev._cord(0)
    finally:
        dev.close()
    ax, ce = np.array(p["axis"]), np.array(p["center_mT"])
    sig_top = float(ax @ (SimDevice._pv(0.0) - ce))
    sig_bot = float(ax @ (SimDevice._pv(6.4) - ce))
    tab = p["table_signal_mT"]
    print(f"rev-1 polarity: angle_sign {p['angle_sign']:+d}, travel {p['travel_mm']:.2f} mm, "
          f"table {tab[0]:.1f}..{tab[-1]:.1f} mT, model top {sig_top:.1f} bottom {sig_bot:.1f}")
    assert p["angle_sign"] == +1
    assert abs(p["travel_mm"] - 6.4) < 0.5, p["travel_mm"]
    assert abs(tab[0] - sig_top) < 1.0 and abs(tab[-1] - sig_bot) < 1.5, (tab[0], tab[-1])
    assert abs(cord_end) < 0.3, cord_end
    line = [ln for ln in calrun.upload_lines("A", shaft, p) if " plat " in ln][0]
    assert line.split()[3] == "-1" and line.split()[-1] == "1", line


def test_old_platform_file_refused():
    old = {"shaft_angle_source": "calibrated", "table_cord_mm": [0, 1], "table_signal_mT": [0, 1],
           "axis": [1, 0, 0], "center_mT": [0, 0, 0], "tension_sign": -1, "top_angle_deg": 0, "travel_mm": 1}
    try:
        calrun.upload_lines("A", None, old)
    except ValueError as e:
        print("refused as expected:", e)
    else:
        raise AssertionError("a platform file without angle_sign was accepted")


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


def test_wrong_sign_arm_halfway_down_stops_on_rise():
    """The 2026-12-12 failure: the arm starts part-way down and the sign releases the cord.
    The return magnets lift the arm with the cord, so 'take-up' sees motion at once and
    the old sweep ran the arm up to the top. Now the field rise stops it within ~0.5 mm."""
    dev = SimDevice(cord=True, tension_sign=-1)
    try:
        dev.th[0] = 3.0 / (2.0 * dev.wdir)                 # cord wound 3 mm: arm 3 mm down
        dev.xa[0] = 3.0
        try:
            _runner(dev).run_platform("A", duty=40, tension_sign=+1, shaft_cal=_shaft())
        except RuntimeError as e:
            print("aborted as expected:", e)
            assert "went UP" in str(e), e
        else:
            raise AssertionError("arm rising while 'winding' was not detected")
        released = 3.0 - dev._cord(0)
        print(f"released {released:.2f} mm before the abort")
        assert released < 0.6, released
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


def _store_shaft(dev, shaft):
    for ln in calrun.upload_lines("A", shaft):
        assert dev.command(ln).ok, ln


def test_device_shaft_roundtrip():
    """What 'cal A shaft show' returns is what was uploaded, at upload precision."""
    shaft = _shaft()
    dev = SimDevice(cord=True)
    try:
        assert calrun.read_device_shaft(dev, "A") is None        # nothing stored yet
        _store_shaft(dev, shaft)
        got = calrun.read_device_shaft(dev, "A")
    finally:
        dev.close()
    assert got["source"] == "device"
    assert calrun.same_shaft(calrun.shaft_compact(got), calrun.shaft_compact(shaft))
    x = np.linspace(-1, 1, 50)
    a1 = calib.apply_shaft(30 * np.cos(x * 3), 30 * np.sin(x * 3), shaft)
    a2 = calib.apply_shaft(30 * np.cos(x * 3), 30 * np.sin(x * 3), got)
    assert np.max(np.abs(np.angle(np.exp(1j * (a1 - a2))))) < np.radians(0.02)


def test_platform_with_device_shaft():
    """Rev-1 polarity, no shaft file: the run reads the shaft from the device and finds the
    winding direction from the run itself; the upload is the platform table only, and is
    refused once the device's shaft calibration is different."""
    dev = SimDevice(cord=False, motor_dir=-1)
    try:
        shaft = calib.to_json(_runner(dev).run_shaft("A", duty=60, seconds=6, both=True))
    finally:
        dev.close()
    dev = SimDevice(cord=True, tension_sign=-1, motor_dir=-1)
    try:
        _store_shaft(dev, shaft)
        p = _runner(dev).run_platform("A", duty=40, tension_sign=-1)
        cord_end = dev._cord(0)
        assert p["shaft_source"] == "device" and p["angle_sign"] == +1
        assert abs(p["travel_mm"] - 6.4) < 0.5, p["travel_mm"]
        assert abs(cord_end) < 0.3, cord_end
        assert calrun.platform_shaft_check(dev, p) is None
        lines = calrun.upload_lines("A", None, p)
        assert not any(" shaft " in ln or " lut " in ln for ln in lines)
        calrun.upload(dev, "A", None, p)
        bad = calib.to_json(dict(shaft, lut_corr_deg=[v + 0.5 for v in shaft["lut_corr_deg"]]))
        _store_shaft(dev, bad)
        why = calrun.platform_shaft_check(dev, p)
        print("refused as expected:", why)
        assert why and "not the one" in why
    finally:
        dev.close()


def test_platform_without_device_shaft():
    dev = SimDevice(cord=True)
    try:
        _runner(dev).run_platform("A", 40, -1)
    except RuntimeError as e:
        print("refused as expected:", e)
        assert "no shaft calibration" in str(e)
    else:
        raise AssertionError("must refuse without a shaft calibration")
    finally:
        dev.close()


if __name__ == "__main__":
    test_tension_sign_required()
    test_platform_without_device_shaft()
    test_device_shaft_roundtrip()
    test_platform_with_device_shaft()
    test_old_platform_file_refused()
    test_rev1_polarity_table_not_mirrored()
    test_wrong_sign_aborts_before_much_slack()
    test_wrong_sign_arm_halfway_down_stops_on_rise()
    test_shaft_then_platform()
    print("ok")
