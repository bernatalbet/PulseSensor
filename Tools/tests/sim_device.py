"""Simulated PulseSensor (one branch mechanically modelled) for testing calibration runs.

Model per branch:
  - output shaft angle th (rad) moves at speed k*duty while a jog is active
  - cord wound = r * (th - th_slack0); platform travel x = clip(cord, 0, 6.4 mm):
      cord < 0  -> slack (platform stays at the top, x = 0)
      x = 6.4   -> bottom hard stop: tensioning stalls the shaft
  - shaft TMAG: distorted, offset, rotated ellipse of th (XZ), Y small
  - platform TMAG: smooth non-linear function of x
cord=False removes the cord (free shaft, platform stays at the top).
"""
from __future__ import annotations

import math
import threading
import time

import numpy as np

from pulsesensor.link import Reply, Sample

LANES = [f"{b}{i}" for b in "ABC" for i in (1, 2, 3)]
KB = 133.0 / 32768.0


class SimDevice:
    def __init__(self, cord=True, tension_sign=-1, speed_rps_per_duty=0.8, seed=0):
        self.cord = cord
        self.tsign = tension_sign             # duty sign that winds the cord
        self.k = 2 * math.pi * speed_rps_per_duty
        self.rng = np.random.default_rng(seed)
        self.th = 0.0                          # rad, cord just taut at th = 0 (top)
        self.duty, self.until = 0.0, 0.0
        self.rate = 50
        self.streaming = False
        self.on_sample = None
        self.header: list[str] = []
        self.scale = {"mag_mT_full_scale": 133.0, "ang_lsb_per_deg": 16.0, "rate_hz": 200}
        self.t = 0.0
        self.seq = 0
        self._lock = threading.Lock()
        self._stop = False
        self._thr = threading.Thread(target=self._run, daemon=True)
        self._thr.start()

    # ---- physics
    def _x(self):
        if not self.cord:
            return 0.0
        return float(np.clip(self.tsign * self.th * 2.0, 0.0, 6.4))   # r = 2 mm

    def _step(self, dt):
        if time.monotonic() < self.until and self.duty:
            dth = self.k * self.duty * dt
            if self.cord and self.tsign * dth > 0 and self._x() >= 6.4:
                dth = 0.0                                              # stalled at the bottom
            self.th += dth

    def _sample(self):
        th = self.th
        ph = th + 0.2 * math.sin(2 * th) + 0.08 * math.cos(3 * th)
        u, w = 12 * math.cos(ph), 5 * math.sin(ph)
        sx = 30 + u * math.cos(0.6) - w * math.sin(0.6)
        sz = -8 + u * math.sin(0.6) + w * math.cos(0.6)
        x = self._x()
        p = np.array([2 + 1.1 * x + 0.05 * x * x, -1 + 0.3 * x, 4 - 0.6 * x])
        n = self.rng.normal(0, 0.03, 6)
        s = {"seq": self.seq, "t_us": int(self.t * 1e6)}
        for ln in LANES:
            s["p" + ln] = 1013 * 2048
        s.update({"ax": 0, "ay": 0, "az": 8196, "gx": 0, "gy": 0, "gz": 0})
        ang = int((math.degrees(math.atan2(sz + 8, sx - 30)) % 360) * 16)
        for b in "ABC":
            s.update({f"{b}s_x": int((sx + n[0]) / KB), f"{b}s_y": int((0.5 + n[1]) / KB),
                      f"{b}s_z": int((sz + n[2]) / KB), f"{b}s_a": ang,
                      f"{b}p_x": int((p[0] + n[3]) / KB), f"{b}p_y": int((p[1] + n[4]) / KB),
                      f"{b}p_z": int((p[2] + n[5]) / KB), f"{b}p_a": 0})
        s["flags"] = 0
        self.seq += 1
        return Sample(s)

    def _run(self):
        last = time.monotonic()
        acc = 0.0
        while not self._stop:
            time.sleep(0.01)
            now = time.monotonic()
            acc += now - last
            last = now
            with self._lock:
                while acc >= 0.005:
                    acc -= 0.005
                    self.t += 0.005
                    self._step(0.005)
                    if self.streaming and self.on_sample and (self.seq % (200 // self.rate) == 0 or True):
                        s = self._sample()
                        if self.seq % (200 // self.rate) == 0:
                            self.on_sample(s)
                    else:
                        self.seq += 1

    # ---- protocol subset
    def command(self, line, timeout=3.0, check=True):
        a = line.split()
        with self._lock:
            if a[0] == "sense" and len(a) == 1:
                return Reply(True, f"rate_hz={self.rate}")
            if a[:2] == ["sense", "rate"]:
                self.rate = int(a[2])
                return Reply(True, f"rate_hz={self.rate}")
            if a[:2] == ["stream", "on"]:
                self.streaming = True
                self.scale["rate_hz"] = self.rate
                return Reply(True, "stream=1")
            if a[:2] == ["stream", "off"]:
                self.streaming = False
                return Reply(True, "stream=0")
            if a[0] == "motor":
                if a[2] in ("brake", "coast"):
                    self.duty, self.until = 0.0, 0.0
                else:
                    self.duty = int(a[2]) / 100
                    self.until = time.monotonic() + int(a[3]) / 1000
                return Reply(True, "")
        return Reply(False, "cmd unknown")

    def close(self):
        self._stop = True
