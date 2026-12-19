"""Force calibration (rubber on a scale) + pulse sweep against the simulated device (~60 s)."""
import os
import sys
import tempfile
import threading

import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))
sys.path.insert(0, os.path.dirname(__file__))
from pulsesensor import calrun  # noqa: E402
from sim_device import SimDevice  # noqa: E402


def test_force_cal_and_sweep():
    dev = SimDevice(cord=True, tension_sign=-1, contact_mm=1.5, rubber_k=3.0, f_opt=(2.0, 2.5, 3.0))
    coll = calrun.Collector()
    dev.on_sample = coll
    run = calrun.Runner(dev, coll, print, threading.Event())
    rng = np.random.default_rng(3)
    try:
        # 1. scale calibration on branch A (scale reading = true force + 5 mN noise)
        read = lambda seconds: dev.true_force("A") + rng.normal(0, 0.005)
        res = run.run_force("A", step_mm=0.3, settle_s=0.4, avg_s=0.3, f_max=5.0, p_max=300, read_force=read)
        fp = res["from_pressure"]
        print(f"force cal: {res['points']} points, max {res['f_max_N']:.2f} N; pressure rms {fp['rms_N']:.3f} N, "
              f"max stretch {res['max_stretch_mm']:.3f} mm, suggested brk {res['suggested_brk_mm']:.2f} mm")
        assert "from_stretch" not in res and res["suggested_brk_mm"] > res["max_stretch_mm"]
        assert res["f_max_N"] >= 4.5
        assert fp["rms_N"] < 0.1
        # sensor sees 20 hPa/N on the middle lane, mean of the 3 lanes = 20*(0.9+1+0.85)/3 hPa/N
        assert abs(fp["sensitivity"] - 1 / (20 * 2.75 / 3)) < 0.005, fp["sensitivity"]

        # 2. upload (force only) for all branches
        lines = calrun.upload_lines("A", force=res)
        assert lines[0] == f"cal A force {len(fp['x'])}" and lines[-1] == "cal A commit"
        assert all(ln.split()[2] in ("force", "fp", "commit") for ln in lines)
        assert max(len(ln) for ln in lines) < 250 and max(len(ln.split()) for ln in lines) <= 40
        for b in "ABC":
            calrun.upload(dev, b, force=res)

        # 3. sweep: all 3 branches, 0.5..5 N
        levels = [0.5 * k for k in range(1, 11)]
        csv_path = os.path.join(tempfile.mkdtemp(), "sweep.csv")
        sw = run.run_sweep(list("ABC"), "force", levels, settle_s=0.6, record_s=4.0, csv_path=csv_path)
    finally:
        dev.close()
    print("best:", sw["best"])
    for b, f_opt in zip("ABC", (2.0, 2.5, 3.0)):
        assert abs(sw["best"][b]["level"] - f_opt) <= 0.5, (b, sw["best"][b])
        assert sw["best"][b]["sensor"] == f"{b}2"
    hr = sw["rows"][3]["A2"]["hr_bpm"]
    assert hr and abs(hr - 72) < 4, hr
    assert os.path.getsize(csv_path) > 10000


def test_force_cal_platform_lifts():
    """The protection platform lifts below the stop force (bench, Dec 2026: at ~3 N): the
    device unwinds and goes idle. The run must take that as the end of the range and
    release, not press again (it lifted 3 more times) and not keep the points measured
    while it lifted."""
    dev = SimDevice(cord=True, tension_sign=-1, contact_mm=1.5, rubber_k=3.0, lift_force=2.0)
    coll = calrun.Collector()
    dev.on_sample = coll
    log = []
    run = calrun.Runner(dev, coll, lambda m: (log.append(m), print(m)), threading.Event())
    try:
        read = lambda seconds: dev.true_force("A")
        res = run.run_force("A", step_mm=0.2, settle_s=0.4, avg_s=0.3, f_max=5.0, p_max=1000, read_force=read)
    finally:
        dev.close()
    lifts = [m for m in log if "platform lifted" in m and m.startswith("x=")]
    assert len(lifts) == 1, lifts
    assert res["stopped_by"] and "platform lifted" in res["stopped_by"]
    assert 1.4 <= res["f_max_N"] <= 2.0, res["f_max_N"]      # last good step: lift at 2 N, 0.6 N per step
    assert res["from_pressure"]["rms_N"] < 0.1
    downs = [m for m in log if m.startswith("x=") and "hPa" in m]
    assert downs[-1].startswith("x=0.00"), downs[-1]           # released all the way back up


if __name__ == "__main__":
    test_force_cal_platform_lifts()
    test_force_cal_and_sweep()
    print("ok")
