"""Run both calibrations on the simulated device and write the firmware upload commands
(used by the host-compiled firmware control test, tests/host)."""
import os
import sys
import threading

sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))
sys.path.insert(0, os.path.dirname(__file__))
from pulsesensor import calib, calrun  # noqa: E402
from sim_device import SimDevice       # noqa: E402


def run(cord, fn, motor_dir):
    dev = SimDevice(cord=cord, tension_sign=-1, motor_dir=motor_dir)
    coll = calrun.Collector()
    dev.on_sample = coll
    try:
        return fn(calrun.Runner(dev, coll, lambda t: None, threading.Event()))
    finally:
        dev.close()


for mdir, name in ((1, "cal_A.txt"), (-1, "cal_A_rev1.txt")):
    shaft = calib.to_json(run(False, lambda r: r.run_shaft("A", 60, 6, True), mdir))
    plat = calib.to_json(run(True, lambda r: r.run_platform("A", 40, -1, shaft), mdir))
    out = os.path.join(os.path.dirname(__file__), "host", name)
    with open(out, "w") as f:
        f.write("\n".join(calrun.upload_lines("A", shaft, plat)) + "\n")
    print(f"wrote {out}: top {plat['top_angle_deg']:.2f} deg, travel {plat['travel_mm']:.2f} mm, "
          f"sign {plat['tension_sign']}, angle sign {plat['angle_sign']}")
