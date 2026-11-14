"""Calibration measurement procedures (run in a worker thread; GUI independent).

Both procedures switch the stream to 200 Hz (magnetic sensors are read every 5 ms),
collect labelled samples, drive the motor and return the analysis from calib.py.
"""
from __future__ import annotations

import glob
import json
import os
import threading
import time
from typing import Callable

import numpy as np

from . import calib
from .link import Device

CALIB_DIR = os.path.join(os.path.dirname(__file__), "..", "calib")


class Aborted(Exception):
    pass


class Collector:
    """Receives stream samples (from the device reader thread) and labels them."""

    def __init__(self):
        self.samples: list = []
        self.labels: list = []
        self.phase: str | None = None
        self.active = False
        self._lock = threading.Lock()

    def __call__(self, s):
        if self.active:
            with self._lock:
                self.samples.append(s)
                self.labels.append(self.phase)

    def mark(self) -> int:
        with self._lock:
            return len(self.samples)

    def relabel(self, i0: int, i1: int, label: str | None):
        with self._lock:
            for i in range(i0, min(i1, len(self.labels))):
                self.labels[i] = label

    def snapshot(self):
        with self._lock:
            return list(self.samples), list(self.labels)

    def reset(self):
        with self._lock:
            self.samples, self.labels = [], []


class Runner:
    def __init__(self, dev: Device, coll: Collector, log: Callable[[str], None], stop: threading.Event):
        self.dev, self.coll, self.log, self.stop = dev, coll, log, stop

    # -- helpers
    def cmd(self, line: str, timeout: float = 5.0):
        r = self.dev.command(line, timeout=timeout, check=False)
        if not r.ok:
            raise RuntimeError(f"{line}: {r.status}")
        return r

    def sleep(self, s: float, branch: str | None = None):
        end = time.monotonic() + s
        while time.monotonic() < end:
            if self.stop.is_set():
                if branch:
                    self.dev.command(f"motor {branch} brake", check=False)
                raise Aborted()
            time.sleep(0.02)

    def start_fast_stream(self) -> int:
        prev = int(self.cmd("sense").kv().get("rate_hz", 50))
        self.cmd("sense rate 200")
        self.cmd("stream on")
        self.sleep(0.3)
        return prev

    def restore(self, prev_rate: int, branch: str):
        self.coll.active = False
        self.dev.command(f"motor {branch} brake", check=False)
        self.dev.command(f"sense rate {prev_rate}", check=False)
        self.dev.command("stream off", check=False)   # caller restarts it if wanted

    def scales(self):
        sc = self.dev.scale
        return sc.get("mag_mT_full_scale", 133.0) / 32768.0, sc.get("ang_lsb_per_deg", 16.0)

    def recent(self, b: str, seconds: float, kb: float, shaft_cal: dict | None):
        """Mean platform field (mT, 3) and shaft angle (deg, wrapped) over the last seconds."""
        samples, _ = self.coll.snapshot()
        n = max(1, int(200 * seconds))
        win = samples[-n:]
        if not win:
            raise RuntimeError("no stream data")
        B = np.array([[s[f"{b}p_x"], s[f"{b}p_y"], s[f"{b}p_z"]] for s in win], float) * kb
        ang = shaft_angle_deg(win, b, kb, shaft_cal, self.scales()[1])
        a = np.degrees(np.angle(np.mean(np.exp(1j * np.radians(ang)))))   # circular mean
        return B.mean(axis=0), B, a

    # -- shaft --------------------------------------------------------------------
    def run_shaft(self, b: str, duty: int, seconds: float, both: bool) -> dict:
        self.coll.reset()
        prev = self.start_fast_stream()
        try:
            self.coll.active = True
            dirs = [(+1, "fwd"), (-1, "rev")] if both else [(+1, "fwd")]
            for sign, name in dirs:
                self.log(f"shaft {b}: {name} {sign * duty}% for {seconds:.0f} s")
                self.coll.phase = None
                self.cmd(f"motor {b} {sign * duty} {int(seconds * 1000)}")
                self.sleep(0.4, b)                      # spin-up: not used
                self.coll.phase = name
                self.sleep(seconds - 0.6, b)
                self.coll.phase = None
                self.sleep(0.6, b)                      # end of run + brake
        finally:
            self.restore(prev, b)
        samples, labels = self.coll.snapshot()
        kb, _ = self.scales()
        sel = [(s, lb) for s, lb in zip(samples, labels) if lb]
        if len(sel) < 200:
            raise RuntimeError(f"only {len(sel)} samples recorded")
        t = np.array([s["t_us"] for s, _ in sel]) / 1e6
        x = np.array([s[f"{b}s_x"] for s, _ in sel]) * kb
        y = np.array([s[f"{b}s_y"] for s, _ in sel]) * kb
        z = np.array([s[f"{b}s_z"] for s, _ in sel]) * kb
        seg = np.array([0 if lb == "fwd" else 1 for _, lb in sel])
        res = calib.shaft_calibration(t, x, z, seg)
        res.update({"branch": b, "duty": duty, "_t": t, "_x": x, "_y": y, "_z": z, "_seg": seg})
        return res

    # -- platform -------------------------------------------------------------------
    def run_platform(self, b: str, duty: int, step_ms: int, max_steps: int,
                     tension_sign: int | None, shaft_cal: dict | None) -> dict:
        self.coll.reset()
        prev = self.start_fast_stream()
        kb, _ = self.scales()
        step_wait = step_ms / 1000 + 0.08

        def step(sign: int, label: str):
            i0 = self.coll.mark()
            self.coll.phase = label
            B0, _, a0 = self.recent(b, 0.05, kb, shaft_cal)
            self.cmd(f"motor {b} {sign * duty} {step_ms}")
            self.sleep(step_wait, b)
            B1, _, a1 = self.recent(b, 0.05, kb, shaft_cal)
            da = (a1 - a0 + 180) % 360 - 180
            return i0, float(np.linalg.norm(B1 - B0)), da

        try:
            self.coll.active = True
            self.sleep(0.4)
            _, Brest, _ = self.recent(b, 0.4, kb, shaft_cal)
            thr_b = max(0.05, 6 * float(np.linalg.norm(Brest.std(axis=0))))
            thr_a = 0.5
            self.log(f"platform {b}: noise threshold {thr_b:.3f} mT")

            if tension_sign is None:          # start must be the top (fully released)
                _, dB, _ = step(+1, None)
                if dB > thr_b:
                    tension_sign = +1
                else:
                    # '+' released (slack created): '-' first takes the slack up
                    for _ in range(4):
                        _, dB, _ = step(-1, None)
                        if dB > thr_b:
                            tension_sign = -1
                            break
                    else:
                        raise RuntimeError("platform does not move in either direction "
                                           "(cord attached? start from the released top position)")
                self.log(f"tension direction: {'+' if tension_sign > 0 else '-'}")
                # back to the top before the sweep
                for _ in range(max_steps):
                    _, dB, _ = step(-tension_sign, None)
                    if dB < thr_b:
                        break

            # down sweep (tension) until the shaft stalls at the bottom
            total, stalls, moving = 0.0, 0, False
            for k in range(max_steps):
                i0, dB, da = step(tension_sign, "down")
                if not moving and dB < thr_b:      # still taking up slack at the top
                    self.coll.relabel(i0, self.coll.mark(), "slack")
                    continue
                moving = True
                total += abs(da)
                stalls = stalls + 1 if abs(da) < thr_a else 0
                if stalls >= 3 or total > 300:
                    break
            self.log(f"down sweep: {k + 1} steps, {total:.0f} deg")

            # up sweep (release) until the platform stops following -> slack
            slack, total_up = 0, 0.0
            for k in range(max_steps):
                i0, dB, da = step(-tension_sign, "up")
                total_up += abs(da)
                if abs(da) > thr_a and dB < thr_b:
                    slack += 1
                    self.coll.relabel(i0, self.coll.mark(), "slack")
                else:
                    slack = 0
                if slack >= 2 or total_up > total + 60:
                    break
            self.log(f"up sweep: {k + 1} steps, {total_up:.0f} deg, slack detected={slack >= 2}")

            # re-tension: wind back until the platform moves again
            for _ in range(20):
                _, dB, _ = step(tension_sign, None)
                if dB > thr_b:
                    break
            self.log("cord re-tensioned")
        finally:
            self.restore(prev, b)

        samples, labels = self.coll.snapshot()
        ang = np.unwrap(np.radians(shaft_angle_deg(samples, b, kb, shaft_cal, self.scales()[1])))
        theta = np.degrees(ang) * tension_sign            # + = tension
        mask = np.array([lb in ("down", "up") for lb in labels])
        if mask.sum() < 50:
            raise RuntimeError("not enough sweep samples")
        B = np.array([[s[f"{b}p_x"], s[f"{b}p_y"], s[f"{b}p_z"]] for s in samples], float) * kb
        down = np.array([lb == "down" for lb in labels])
        res = calib.platform_calibration(theta[mask], B[mask], down[mask])
        res.update({"branch": b, "tension_sign": tension_sign, "duty": duty,
                    "shaft_angle_source": "calibrated" if shaft_cal else "on-chip (uncalibrated)"})
        return res


def shaft_angle_deg(samples, b, kb, shaft_cal, ang_lsb) -> np.ndarray:
    if shaft_cal:
        x = np.array([s[f"{b}s_x"] for s in samples], float) * kb
        z = np.array([s[f"{b}s_z"] for s in samples], float) * kb
        return np.degrees(calib.apply_shaft(x, z, shaft_cal))
    return np.array([s[f"{b}s_a"] for s in samples], float) / ang_lsb


# ------------------------------------------------------------------------------ files
def save(res: dict) -> str:
    os.makedirs(CALIB_DIR, exist_ok=True)
    path = os.path.join(CALIB_DIR, f"{res['branch']}_{res['type']}_{time.strftime('%Y%m%d_%H%M%S')}.json")
    with open(path, "w", encoding="utf-8") as f:
        json.dump(calib.to_json(res), f, indent=1)
    return os.path.normpath(path)


def load_latest(branch: str, kind: str) -> tuple[dict | None, str | None]:
    files = sorted(glob.glob(os.path.join(CALIB_DIR, f"{branch}_{kind}_*.json")))
    if not files:
        return None, None
    with open(files[-1], encoding="utf-8") as f:
        return json.load(f), os.path.normpath(files[-1])
