"""Run both calibrations on the simulated device and write the firmware upload commands
(used by the host-compiled firmware control test, tests/host)."""
import os
import sys
import threading

sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))
sys.path.insert(0, os.path.dirname(__file__))
from pulsesensor import calib, calrun  # noqa: E402
from sim_device import SimDevice       # noqa: E402


def run(cord, fn):
    dev = SimDevice(cord=cord, tension_sign=-1)
    coll = calrun.Collector()
    dev.on_sample = coll
    try:
        return fn(calrun.Runner(dev, coll, lambda t: None, threading.Event()))
    finally:
        dev.close()


shaft = calib.to_json(run(False, lambda r: r.run_shaft("A", 60, 6, True)))
plat = calib.to_json(run(True, lambda r: r.run_platform("A", 40, 150, 80, None, shaft)))
out = os.path.join(os.path.dirname(__file__), "host", "cal_A.txt")
with open(out, "w") as f:
    f.write("\n".join(calrun.upload_lines("A", shaft, plat)) + "\n")
print(f"wrote {out}: top {plat['top_angle_deg']:.2f} deg, travel {plat['travel_mm']:.2f} mm, sign {plat['tension_sign']}")
