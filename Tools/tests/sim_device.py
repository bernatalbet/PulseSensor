"""Simulated PulseSensor for testing calibration and measurement procedures.

Per branch:
  - output shaft angle th (rad); jogs move it at k*duty; `ctrl <b> pos|force` moves it
    toward a target (ideal position loop)
  - a positive duty turns th by motor_dir (rev 1: -1, the shaft angle runs backwards);
    cord wound = r * tension_sign * motor_dir * th; platform travel x = clip(cord, 0, 6.4 mm)
    (cord < 0 -> slack, arm stays at the top; 6.4 = bottom stop)
  - shaft TMAG: distorted, offset, rotated ellipse of th (XZ); platform TMAG: smooth f(x),
    strongest at the top (~40 mT) and falling toward the bottom (~7 mT), as on rev 1
  - rubber / wrist under the head: F = k * max(0, x - x_contact)  (N)
  - pressure sensors: 20 hPa per N of contact force + arterial pulse whose amplitude
    depends on the hold-down force (peak at an optimal force, as in tonometry)
cord=False removes the cord (free shaft, platform stays at the top).
sticky_arm=True: the arm does not rise by itself when the cord is released (it follows the
cord down only). friction=True: the shaft needs more duty at some angles (up to 50 %).
`ctrl <b> probe ...` follows the firmware probe (80 ms window end checks).
"""
from __future__ import annotations

import math
import threading
import time

import numpy as np

from pulsesensor.link import Reply, Sample

LANES = [f"{b}{i}" for b in "ABC" for i in (1, 2, 3)]
BR = "ABC"
KB = 133.0 / 32768.0
KC = 30.0                                   # cord/structure stiffness N/mm (stretch telemetry)


class SimDevice:
    def __init__(self, cord=True, tension_sign=-1, speed_rps_per_duty=0.8, seed=0, motor_dir=1,
                 contact_mm=1.5, rubber_k=3.0, f_opt=(2.0, 2.5, 3.0), sticky_arm=False, friction=False,
                 lift_force=None):
        self.cord = cord
        self.sticky = sticky_arm
        self.friction = friction
        self.xa = [0.0, 0.0, 0.0]            # arm position (mm, 0 = top)
        self.pr = [None, None, None]         # running probe state
        self.pr_last = [("none", 0.0)] * 3
        self.pr_k = [0.0, 0.0, 0.0]
        self.tsign = tension_sign
        self.mdir = motor_dir
        self.wdir = tension_sign * motor_dir     # direction of th that winds the cord
        self.k = 2 * math.pi * speed_rps_per_duty
        self.rng = np.random.default_rng(seed)
        self.th = [0.0, 0.0, 0.0]
        self.duty = [0.0, 0.0, 0.0]
        self.until = [0.0, 0.0, 0.0]
        self.target = [None, None, None]     # cord mm when under ctrl
        self.force_cal = [False, False, False]
        self._pending_force = None
        self.shaft_dev = [None, None, None]  # committed shaft cal: (ellipse floats, lut ints)
        self._pending_shaft = {}             # branch -> [ellipse, lut]
        self.contact = contact_mm
        self.rubber_k = rubber_k
        self.lift_force = lift_force         # N: above it the protection platform lifts (breakaway)
        self.unwinding = [0.0, 0.0, 0.0]     # breakaway flagged until this time (the device unwinds)
        self.f_opt = f_opt
        self.streaming = False
        self.on_sample = None
        self.header: list[str] = []
        self.scale = {"mag_mT_full_scale": 133.0, "ang_lsb_per_deg": 16.0, "rate_hz": 200,
                      "p_lsb_per_hpa": 2048.0}
        self.t = 0.0
        self.seq = 0
        self._lock = threading.Lock()
        self._stop = False
        self._thr = threading.Thread(target=self._run, daemon=True)
        self._thr.start()

    # ---- physics
    def _x(self, i):
        return self.xa[i] if self.cord else 0.0

    def _cord(self, i):
        return self.wdir * self.th[i] * 2.0

    def _drive(self, i, duty, dt):
        if self.friction and abs(duty) < 0.35 + 0.15 * max(0.0, math.sin(3 * self.th[i])):
            return                                          # stuck at this angle
        dth = self.mdir * self.k * duty * dt
        if self.cord and self.wdir * dth > 0 and self.xa[i] >= 6.4 and self._cord(i) >= 6.6:
            dth = 0.0                                       # stalled: cord fully stretched at the bottom
        self.th[i] += dth

    @staticmethod
    def _pv(x):
        return np.array([14 - 1.6 * x, -1 + 0.2 * x, -38 + 5.0 * x])

    def _probe_slot(self, i):
        p = self.pr[i]
        end = None
        if len(p["hist"]) >= 16:
            th0, xa0 = p["hist"][-16]
            da = abs(math.degrees(self.th[i] - th0))
            db = float(np.linalg.norm(self._pv(self.xa[i]) - self._pv(xa0))) + abs(self.rng.normal(0, 0.03))
            bmag = float(np.linalg.norm(self._pv(self.xa[i])))
            if p["until"] != "none" and bmag - p["bmag0"] > max(1.0, 4 * p["thr"]):
                end = "rise"                                # 'winding' but the arm went up
            elif p["until"] == "move" and db > p["thr"]:
                end = "moved"
            elif da < 1.0:
                end = "stall"
            elif p["until"] == "still" and da >= 3.0:
                k = self.pr_k[i]
                decide = k <= 0 or k * da >= 2 * p["thr"]
                lim = 0.5 * k * da if k > 0 else p["thr"]
                if decide and db < lim:
                    end = "still"
                elif db > 2 * p["thr"]:
                    self.pr_k[i] = k + 0.05 * (db / da - k) if k > 0 else db / da
        p["hist"].append((self.th[i], self.xa[i]))
        p["deg"] = abs(math.degrees(self.th[i] - p["th0"]))
        if end is None and p["deg"] >= p["max_deg"]:
            end = "angle"
        if end is None and len(p["hist"]) >= p["max_slots"]:
            end = "timeout"
        if end:
            self.pr_last[i] = (end, p["deg"])
            self.pr[i] = None

    def true_force(self, b: str) -> float:
        return self.rubber_k * max(0.0, self._x(BR.index(b)) - self.contact)

    def _step(self, dt):
        now = time.monotonic()
        for i in range(3):
            if self.target[i] is not None:                  # ideal position loop
                th_t = self.target[i] / 2.0 * self.wdir
                d = th_t - self.th[i]
                lim = self.k * 0.6 * dt
                self.th[i] += max(-lim, min(lim, d))
            elif self.pr[i] is not None:
                self._drive(i, self.pr[i]["duty"], dt)
            elif now < self.until[i] and self.duty[i]:
                self._drive(i, self.duty[i], dt)
            c = float(np.clip(self._cord(i), 0.0, 6.4))
            if c >= self.xa[i] or not self.sticky:          # the cord pulls the arm down
                self.xa[i] = c
            if self.pr[i] is not None:
                self._probe_slot(i)
            if (self.lift_force is not None and self.target[i] is not None
                    and self.true_force(BR[i]) > self.lift_force):
                # as the firmware: breakaway flagged, the cord unwound until the platform is back
                # on its magnets (here: off the rubber), then idle with the fault cleared
                self.unwinding[i] = now + 0.5
                self.target[i] = None
                self.th[i] = (self.contact - 0.5) / 2.0 * self.wdir
                self.xa[i] = self.contact - 0.5

    def _pulse(self, i, F):
        """Arterial pressure seen by sensor lane i (hPa): beat waveform x amplitude(F)."""
        b = i // 3
        lane_gain = (0.6, 1.0, 0.5)[i % 3]
        amp_pa = 150.0 * lane_gain * math.exp(-((F - self.f_opt[b]) / 1.2) ** 2) if F > 0.05 else 0.0
        ph = (self.t * 1.2) % 1.0                           # 72 bpm
        wave = math.exp(-((ph - 0.15) / 0.06) ** 2) + 0.4 * math.exp(-((ph - 0.45) / 0.08) ** 2)
        return amp_pa / 100.0 * wave

    def _sample(self):
        s = {"seq": self.seq, "t_us": int(self.t * 1e6)}
        Fs = [self.true_force(b) for b in BR] if self.cord else [0.0, 0.0, 0.0]
        for li, ln in enumerate(LANES):
            F = Fs[li // 3]
            p = 1013.0 + 20.0 * F * (0.9, 1.0, 0.85)[li % 3] + self._pulse(li, F) + self.rng.normal(0, 0.02)
            s["p" + ln] = int(p * 2048)
        s.update({"ax": 0, "ay": 0, "az": 8196, "gx": 0, "gy": 0, "gz": 0})
        n = self.rng.normal(0, 0.03, (3, 6))
        for bi, b in enumerate(BR):
            th = self.th[bi]
            ph = th + 0.2 * math.sin(2 * th) + 0.08 * math.cos(3 * th)
            u, w = 12 * math.cos(ph), 5 * math.sin(ph)
            sx = 30 + u * math.cos(0.6) - w * math.sin(0.6)
            sz = -8 + u * math.sin(0.6) + w * math.cos(0.6)
            x = self._x(bi)
            pv = self._pv(x)
            ang = int((math.degrees(math.atan2(sz + 8, sx - 30)) % 360) * 16)
            s.update({f"{b}s_x": int((sx + n[bi, 0]) / KB), f"{b}s_y": int((0.5 + n[bi, 1]) / KB),
                      f"{b}s_z": int((sz + n[bi, 2]) / KB), f"{b}s_a": ang,
                      f"{b}p_x": int((pv[0] + n[bi, 3]) / KB), f"{b}p_y": int((pv[1] + n[bi, 4]) / KB),
                      f"{b}p_z": int((pv[2] + n[bi, 5]) / KB), f"{b}p_a": 0})
        for bi, b in enumerate(BR):
            cord = self.wdir * self.th[bi] * 2.0 if self.cord else 0.0
            F = Fs[bi]
            s[f"{b}_xs"] = int(cord * 100)
            s[f"{b}_xp"] = int((cord - (0.3 + F) / KC) * 100)
            s[f"{b}_f"] = int((F + self.rng.normal(0, 0.02)) * 100) if self.force_cal[bi] else -32768
            s[f"{b}_duty"] = 0
            brk = time.monotonic() < self.unwinding[bi]
            s[f"{b}_mode"] = 1 if self.target[bi] is not None else 0
            s[f"{b}_fault"] = 0x02 if brk else 0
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
                    if self.streaming and self.on_sample:
                        self.on_sample(self._sample())
                    else:
                        self.seq += 1

    # ---- protocol subset
    def command(self, line, timeout=3.0, check=True):
        a = line.split()
        with self._lock:
            if a[0] == "sense" and len(a) == 1:
                return Reply(True, "rate_hz=200")
            if a[:2] == ["stream", "on"]:
                self.streaming = True
                return Reply(True, "stream=1")
            if a[:2] == ["stream", "off"]:
                self.streaming = False
                return Reply(True, "stream=0")
            if a[0] == "ctrl":
                if len(a) == 1:
                    lines = [f"{b} mode={'probe' if self.pr[i] else 'pos' if self.target[i] is not None else 'idle'}"
                             f" fault=- travel=6.40 probe={self.pr_last[i][0] if not self.pr[i] else 'none'}"
                             f" probe_deg={(self.pr[i]['deg'] if self.pr[i] else self.pr_last[i][1]):.1f}"
                             for i, b in enumerate(BR)]
                    return Reply(True, "guard=1", lines)
                if len(a) >= 7 and a[2] == "probe":
                    i = BR.index(a[1])
                    self.target[i] = None
                    self.duty[i] = 0.0
                    self.pr[i] = {"duty": int(a[3]) / 100, "max_slots": int(a[4]) // 5, "max_deg": float(a[5]),
                                  "thr": float(a[6]), "until": a[7] if len(a) > 7 else "still",
                                  "hist": [], "th0": self.th[i], "deg": 0.0,
                                  "bmag0": float(np.linalg.norm(self._pv(self.xa[i])))}
                    self.pr_last[i] = ("none", 0.0)
                    if self.pr[i]["until"] == "move":
                        self.pr_k[i] = 0.0
                    return Reply(True, "probe=1")
                bs = list(BR) if a[1] == "all" else [a[1]] if a[1] in BR else []
                for b in bs:
                    i = BR.index(b)
                    if len(a) >= 4 and a[2] == "pos":
                        self.target[i] = float(a[3])
                    elif len(a) >= 4 and a[2] == "force":
                        if not self.force_cal[i]:
                            return Reply(False, "ctrl no force calibration")
                        self.target[i] = self.contact + float(a[3]) / self.rubber_k
                    elif len(a) >= 3 and a[2] == "idle":
                        self.target[i] = None
                return Reply(True, "")
            if a[0] == "cal":
                i = BR.index(a[1])
                if a[2:] == ["shaft", "show"]:
                    if self.shaft_dev[i] is None:
                        return Reply(False, "cal no shaft calibration")
                    ell, lut = self.shaft_dev[i]
                    lines = [f"lut {k} " + " ".join(str(v) for v in lut[k:k + 32]) for k in range(0, 256, 32)]
                    xc, zc, ea, eb, rot = ell
                    return Reply(True, f"shaft=1 xc={xc:.6f} zc={zc:.6f} a={ea:.6f} b={eb:.6f} "
                                       f"rot={rot:.7f} n=256", lines)
                if a[2] == "shaft" and len(a) >= 8:
                    self._pending_shaft[i] = [[float(v) for v in a[3:8]], [None] * 256]
                elif a[2] == "lut" and i in self._pending_shaft:
                    k0 = int(a[3])
                    for k, v in enumerate(a[4:]):
                        self._pending_shaft[i][1][k0 + k] = int(v)
                elif a[2] == "commit" and i in self._pending_shaft:
                    ell, lut = self._pending_shaft.pop(i)
                    if None in lut:
                        return Reply(False, "cal incomplete lut")
                    self.shaft_dev[i] = (ell, lut)
                if a[2:4] == ["force", "off"]:
                    self.force_cal[i] = False
                elif a[2] == "force":
                    self._pending_force = i
                elif a[2] == "commit" and self._pending_force == i:
                    self.force_cal[i] = True
                    self._pending_force = None
                return Reply(True, "")
            if a[0] == "ping":
                return Reply(True, "pong")
            if a[0] == "motor":
                i = BR.index(a[1]) if a[1] in BR else 0
                self.target[i] = None
                if self.pr[i] is not None:
                    self.pr_last[i] = ("abort", self.pr[i]["deg"])
                    self.pr[i] = None
                if a[2] in ("brake", "coast"):
                    self.duty[i], self.until[i] = 0.0, 0.0
                else:
                    self.duty[i] = int(a[2]) / 100
                    self.until[i] = time.monotonic() + int(a[3]) / 1000
                return Reply(True, "")
        return Reply(False, "cmd unknown")

    def close(self):
        self._stop = True
