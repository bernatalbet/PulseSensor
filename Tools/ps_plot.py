#!/usr/bin/env python3
"""Live plot of the PulseSensor stream.

Rows: one per branch (A, B, C).
  col 1: the 3 pressures of the branch (hPa, DC removed when --ac)
  col 2: shaft angle (deg) and platform |B| (mT)
Bottom: accelerometer (g).

    python ps_plot.py [--port COM7] [--window 10] [--ac]
"""
import argparse
import math
import sys
from collections import deque

import numpy as np
import pyqtgraph as pg
from pyqtgraph.Qt import QtCore, QtWidgets

from pulsesensor import Device

LANES = [f"{b}{i}" for b in "ABC" for i in (1, 2, 3)]
COLORS = ["#e6550d", "#3182bd", "#31a354"]


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--port")
    ap.add_argument("--window", type=float, default=10.0, help="seconds shown")
    ap.add_argument("--div", type=int, default=1)
    ap.add_argument("--ac", action="store_true", help="remove the moving average from pressures (pulse view)")
    args = ap.parse_args()

    dev = Device(args.port)
    n = int(200 / args.div * args.window)
    buf = {k: deque(maxlen=n) for k in ["t"] + LANES + ["Ang", "Bng", "Cng", "Ab", "Bb", "Cb", "ax", "ay", "az"]}
    pending = deque()
    dev.on_sample = pending.append          # reader thread -> GUI thread
    dev.command(f"stream on {args.div}")

    app = QtWidgets.QApplication(sys.argv)
    win = pg.GraphicsLayoutWidget(title=f"PulseSensor {dev.port}")
    win.resize(1400, 900)
    curves = {}
    for r, b in enumerate("ABC"):
        p = win.addPlot(row=r, col=0, title=f"Branch {b} pressure (hPa)")
        p.addLegend(offset=(5, 5))
        for i in range(3):
            curves[f"{b}{i + 1}"] = p.plot(pen=COLORS[i], name=f"{b}{i + 1}")
        q = win.addPlot(row=r, col=1, title=f"Branch {b}: shaft angle (deg) / platform |B| (mT)")
        q.addLegend(offset=(5, 5))
        curves[f"{b}ng"] = q.plot(pen=COLORS[0], name="shaft deg")
        curves[f"{b}b"] = q.plot(pen=COLORS[1], name="plat |B|")
    pa = win.addPlot(row=3, col=0, colspan=2, title="Accelerometer (g)")
    pa.addLegend(offset=(5, 5))
    for i, k in enumerate(("ax", "ay", "az")):
        curves[k] = pa.plot(pen=COLORS[i], name=k)
    status = pg.LabelItem(justify="left")
    win.addItem(status, row=4, col=0, colspan=2)

    flagged = [0]

    def update():
        sc = dev.scale
        kp = sc.get("p_lsb_per_hpa", 2048.0)
        kb = sc.get("mag_mT_full_scale", 133.0) / 32768.0
        ka = sc.get("acc_mg_per_lsb", 0.122) / 1000.0
        kang = sc.get("ang_lsb_per_deg", 16.0)
        while pending:
            s = pending.popleft()
            buf["t"].append(s["t_ms"] / 1000.0)
            for ln in LANES:
                buf[ln].append(s["p" + ln] / kp)
            for b in "ABC":
                buf[b + "ng"].append(s[b + "s_a"] / kang)
                buf[b + "b"].append(kb * math.sqrt(s[b + "p_x"] ** 2 + s[b + "p_y"] ** 2 + s[b + "p_z"] ** 2))
            for k in ("ax", "ay", "az"):
                buf[k].append(s[k] * ka)
            flagged[0] += s.flags != 0
        if not buf["t"]:
            return
        t = np.fromiter(buf["t"], float)
        t = t - t[-1]
        for k, c in curves.items():
            y = np.fromiter(buf[k], float)
            if args.ac and k in LANES and len(y) > 50:
                kern = np.ones(int(200 / args.div)) / int(200 / args.div)   # 1 s moving average
                y = y - np.convolve(y, kern, mode="same")
            c.setData(t[-len(y):], y)
        status.setText(f"samples={len(t)}  flagged frames={flagged[0]}")

    timer = QtCore.QTimer()
    timer.timeout.connect(update)
    timer.start(40)
    win.show()
    try:
        app.exec()
    finally:
        dev.command("stream off", check=False)
        dev.close()


if __name__ == "__main__":
    main()
