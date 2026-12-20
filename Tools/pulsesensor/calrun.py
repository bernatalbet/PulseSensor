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
        """Stream on (fixed 200 Hz) and firmware guards off: the runs create slack on purpose."""
        self.cmd("ctrl all idle")
        self.cmd("ctrl guard off")
        self.cmd("stream on")
        self.sleep(0.3)
        return 200

    def restore(self, prev_rate: int, branch: str):
        self.coll.active = False
        self.dev.command(f"motor {branch} brake", check=False)
        self.dev.command("ctrl guard on", check=False)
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
        """Free-running shaft (cord removed), one motor run per direction, each from rest.
        The whole run is recorded (device time stamps); the fit keeps only the parts where
        the shaft turns at a steady speed (no spin-up, braking or speed dips) and reports
        how much that was. The raw samples are saved next to the result (save())."""
        if seconds < 3.0:
            raise ValueError("run time must be at least 3 s")
        self.coll.reset()
        prev = self.start_fast_stream()
        try:
            self.coll.active = True
            dirs = [(+1, "fwd"), (-1, "rev")] if both else [(+1, "fwd")]
            for sign, name in dirs:
                self.log(f"shaft {b}: {name} {sign * duty}% for {seconds:.0f} s")
                self.coll.phase = name                  # the whole run, spin-up and brake too
                self.cmd(f"motor {b} {sign * duty} {int(seconds * 1000)}")
                self.sleep(seconds + 0.2, b)
                self.coll.phase = None
                self.sleep(0.4, b)                      # standing still before the next run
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
        for si in res["segments"]:
            self.log(f"shaft {b}: run {si['segment']}: steady {si['used_s']:.1f} of {si['run_s']:.1f} s "
                     f"({si['used_fraction']:.0%}, {abs(si['turns']):.1f} turns, {si['pieces']} piece(s))")
        res.update({"branch": b, "duty": duty, "_t": t, "_x": x, "_y": y, "_z": z, "_seg": seg})
        return res

    # -- platform -------------------------------------------------------------------
    def probe(self, b: str, duty: int, max_ms: int, max_deg: float, b_thr: float, until: str,
              label: str | None) -> tuple[str, float]:
        """One firmware probe (ctrl <b> probe ...): drives continuously and brakes within
        ~80 ms of its end condition. Returns (end, shaft degrees turned)."""
        self.coll.phase = label
        self.cmd(f"ctrl {b} probe {duty} {int(max_ms)} {max_deg:.1f} {b_thr:.4f} {until}")
        end_t = time.monotonic() + max_ms / 1000 + 2.0
        while True:
            self.sleep(0.04, b)
            st = _ctrl_status(self.dev, b)
            if st.get("mode") != "probe":
                return st.get("probe", "abort"), float(st.get("probe_deg", 0.0))
            if time.monotonic() > end_t:
                self.dev.command(f"motor {b} brake", check=False)
                raise RuntimeError("probe did not finish")

    def run_platform(self, b: str, duty: int, tension_sign: int, shaft_cal: dict | None = None) -> dict:
        """Arm travel calibration with the cord attached.

        The shaft angle comes from the shaft calibration stored in the device (read_device_shaft),
        unless one is given (older firmware can't report it: the shaft file on this PC). The
        direction the angle moves while winding is measured in the down sweep.

        Start: arm at the top (least cord tension, return magnets holding it up), cord just
        taut. The cord is held on the spool by friction: slack can make it slip off, so the
        run never releases more than it wound. The arm field is strongest at the top: if it
        grows while 'winding', the arm is going up (the cord is being released) and the
        firmware probe brakes at once ('rise').

        1. take-up: wind until the arm starts to move (cap 60 deg: wrong direction / loose cord)
        2. down: wind until the arm stops while the shaft still turns (= bottom; the firmware
           brakes within ~80 ms, so the cord is barely stretched), or a stall at max duty.
           Friction varies with the shaft angle: a stall gets +10 % duty and a retry.
        3. up: release exactly the angle wound in 1 + 2 (the arm may not follow all the way
           up by itself: the cord can only pull it down).
        The table comes from the down sweep only (cord taut, the arm follows the cord).
        """
        if tension_sign not in (1, -1):
            raise ValueError("tension direction must be given (+ or -)")
        if not shaft_cal:
            shaft_cal = read_device_shaft(self.dev, b)
            if not shaft_cal:
                raise RuntimeError(f"branch {b} has no shaft calibration on the device: run the shaft "
                                   "calibration first (cord removed)")
            self.log(f"shaft calibration of {b}: read from the device")
        self.coll.reset()
        prev = self.start_fast_stream()
        kb, _ = self.scales()
        duty_max = min(duty + 20, 75)
        TAKEUP_MAX_DEG, DOWN_MAX_DEG = 60.0, 330.0
        T = tension_sign

        def fail(msg):
            self.dev.command(f"motor {b} brake", check=False)
            raise RuntimeError(msg)

        def wrong_dir(phase):
            fail(f"{phase}: the arm went UP while winding, so duty {'+' if T > 0 else '-'} releases the cord. "
                 f"Stopped. Re-run with tension direction {'-' if T > 0 else '+'}, arm at the top")

        try:
            self.coll.active = True
            self.sleep(0.5)
            _, Brest, _ = self.recent(b, 0.4, kb, shaft_cal)
            # an 80 ms window compares two single frames: noise of a difference, with margin
            thr_b = max(0.06, 5 * float(np.linalg.norm(Brest.std(axis=0))))
            self.log(f"platform {b}: arm noise threshold {thr_b:.3f} mT, tension "
                     f"{'+' if T > 0 else '-'}, duty {duty}..{duty_max} %")
            wound = 0.0

            # 1. take up the slack until the arm moves (part of the down data: the table's
            #    knee detection finds where the arm starts to follow)
            i_down = self.coll.mark()
            d, used, stalls = duty, 0.0, 0
            while True:
                end, deg = self.probe(b, T * d, 6000, TAKEUP_MAX_DEG - used, thr_b, "move", "down")
                used += deg
                wound += deg
                if end == "moved":
                    break
                if end == "rise":
                    wrong_dir("take-up")
                if end == "stall":
                    stalls = stalls + 1 if d >= duty_max else 0
                    if stalls >= 2:
                        fail("shaft does not turn even at max duty (arm blocked?)")
                    d = min(d + 10, duty_max)
                    continue
                if end == "angle":
                    fail(f"shaft turned {used:.0f} deg in the tension direction without the arm moving: "
                         "wrong tension direction, cord loose, or the arm was not at the top")
                fail(f"take-up probe ended: {end}")
            self.log(f"take-up: {used:.0f} deg until the arm moved")

            # 2. down sweep
            d, down, stalls, why = duty, 0.0, 0, ""
            while True:
                end, deg = self.probe(b, T * d, 20000, DOWN_MAX_DEG - down, thr_b, "still", "down")
                down += deg
                wound += deg
                if deg > 5:
                    d, stalls = duty, 0                       # progress: back to the base duty
                if end == "still":
                    why = "arm stopped (bottom)"
                    break
                if end == "rise":
                    wrong_dir("down sweep")
                if end == "stall":
                    if d >= duty_max:
                        stalls += 1
                        if stalls >= 2:
                            why = f"shaft stalled at {d} %"
                            break
                    d = min(d + 10, duty_max)
                    continue
                if end == "angle":
                    why = "angle cap"
                    break
                fail(f"down probe ended: {end}")
            # trailing samples with the arm already still (last window + braking): not part of
            # the table. Data-driven: the arm field within the noise threshold of its end value.
            self.sleep(0.1)
            n_end = self.coll.mark()
            smp, _ = self.coll.snapshot()
            Bd = np.array([[q[f"{b}p_x"], q[f"{b}p_y"], q[f"{b}p_z"]] for q in smp[i_down:n_end]], float) * kb
            if len(Bd) > 10:
                tail = np.linalg.norm(Bd - Bd[-5:].mean(axis=0), axis=1) > thr_b / 2
                last_moving = int(np.nonzero(tail)[0][-1]) if tail.any() else len(Bd) - 1
                self.coll.relabel(i_down + last_moving + 1, n_end, "bottom")
            self.log(f"down sweep: {down:.0f} deg ({why})")

            # 3. release exactly what was wound
            d, left, stalls = duty, wound, 0
            while left > 2.0:
                end, deg = self.probe(b, -T * d, 20000, left, 0.0, "none", "up")
                left -= deg
                if deg > 5:
                    d, stalls = duty, 0
                if end == "stall":
                    if d >= duty_max:
                        stalls += 1
                        if stalls >= 2:
                            self.log(f"release stalled with {left:.0f} deg left")
                            break
                    d = min(d + 10, duty_max)
                elif end not in ("angle",):
                    fail(f"release probe ended: {end}")
            self.log(f"released {wound - max(left, 0):.0f} of {wound:.0f} deg (back to the start)")
        finally:
            self.coll.phase = None
            self.restore(prev, b)

        samples, labels = self.coll.snapshot()
        ang = np.unwrap(np.radians(shaft_angle_deg(samples, b, kb, shaft_cal, self.scales()[1])))
        mask = np.array([lb == "down" for lb in labels])
        if mask.sum() < 50:
            raise RuntimeError("not enough down-sweep samples")
        # Direction the calibrated angle moves while winding, from the down sweep itself (it
        # only winds). The motor polarity and the magnet orientation are independent.
        turned = float(np.degrees(ang[mask][-1] - ang[mask][0]))
        if abs(turned) < 20.0:
            raise RuntimeError(f"the shaft turned only {turned:.0f} deg during the down sweep")
        A = 1 if turned > 0 else -1
        if shaft_cal.get("segments"):                     # a shaft file also knows it: cross-check
            try:
                expect = tension_sign * motor_dir(shaft_cal)
                if expect != A:
                    self.log(f"note: the shaft file predicts angle direction {expect:+d}, measured {A:+d} "
                             "(using the measured one)")
            except ValueError:
                pass
        theta = np.degrees(ang) * A                       # + = cord wound
        B = np.array([[s[f"{b}p_x"], s[f"{b}p_y"], s[f"{b}p_z"]] for s in samples], float) * kb
        bm = np.linalg.norm(B[mask], axis=1)
        if bm[-20:].mean() > bm[:20].mean() + 1.0:
            raise RuntimeError(f"arm field grew during the down sweep ({bm[:20].mean():.1f} -> "
                               f"{bm[-20:].mean():.1f} mT): the arm went up, i.e. the tension direction "
                               "is wrong or the arm did not start at the top. Nothing saved")
        res = calib.platform_calibration(theta[mask], B[mask], np.ones(int(mask.sum()), bool))
        top_unw = res["theta0_deg"] * A                     # theta = A * unwrapped angle
        res.update({"branch": b, "tension_sign": tension_sign, "angle_sign": A, "duty": duty,
                    "top_angle_deg": float((top_unw + 180.0) % 360.0 - 180.0),
                    "shaft_angle_source": "calibrated",
                    "shaft_source": shaft_cal.get("source", "file"),
                    # the shaft calibration this table belongs to, as the device holds it
                    "shaft_used": shaft_compact(shaft_cal)})
        return res


SHAFT_LUT_N = 256                                  # ctrl.h CTRL_SHAFT_LUT_N


def lut_centers() -> np.ndarray:
    """Bin centers of the shaft table, as in calib.shaft_calibration and the firmware."""
    w = 2 * np.pi / SHAFT_LUT_N
    return -np.pi + (np.arange(SHAFT_LUT_N) + 0.5) * w


def read_device_shaft(dev, b: str) -> dict | None:
    """The shaft calibration stored in the device (cal <b> shaft show), in the same form as a
    shaft file (enough for apply_shaft). None: the device has none, or its firmware can't
    report it."""
    r = dev.command(f"cal {b} shaft show", timeout=3.0, check=False)
    if not r.ok:
        return None
    lut: list[int | None] = [None] * SHAFT_LUT_N
    for ln in r.lines:
        p = ln.split()
        if len(p) >= 3 and p[0] == "lut":
            start = int(p[1])
            for k, v in enumerate(p[2:]):
                if 0 <= start + k < SHAFT_LUT_N:
                    lut[start + k] = int(v)
    kv = r.kv()
    if any(v is None for v in lut) or not all(k in kv for k in ("xc", "zc", "a", "b", "rot")):
        raise RuntimeError(f"cal {b} shaft show: incomplete answer")
    return {"type": "shaft", "source": "device", "branch": b,
            "ellipse": {k: float(kv[k]) for k in ("xc", "zc", "a", "b", "rot")},
            "lut_phi_rad": lut_centers().tolist(),
            "lut_corr_deg": [v / 100.0 for v in lut]}


def shaft_compact(shaft_cal: dict) -> dict:
    """A shaft calibration as the device stores it (upload precision): to tell whether the
    device still holds the one a platform table was made with."""
    e = shaft_cal["ellipse"]
    lut = np.clip(np.round(np.asarray(shaft_cal["lut_corr_deg"], float) * 100), -32767, 32767).astype(int)
    return {"ellipse": [round(float(e[k]), 5) for k in ("xc", "zc", "a", "b", "rot")], "lut_cdeg": lut.tolist()}


def same_shaft(a: dict, b: dict) -> bool:
    return (a["lut_cdeg"] == b["lut_cdeg"] and
            all(abs(x - y) <= 2e-5 for x, y in zip(a["ellipse"], b["ellipse"])))


def platform_shaft_check(dev, plat: dict) -> str | None:
    """A platform table made with the device's shaft calibration may only go to a device that
    still holds that calibration. None = fine, else the reason."""
    b = plat.get("branch", "?")
    cur = read_device_shaft(dev, b)
    if cur is None:
        return f"the device has no shaft calibration on branch {b}, or its firmware can't report it"
    if not same_shaft(shaft_compact(cur), plat["shaft_used"]):
        return (f"the shaft calibration of branch {b} on the device is not the one this platform "
                "calibration was made with (another device, or the shaft was calibrated again): re-run "
                "the platform calibration")
    return None


def motor_dir(shaft_cal: dict) -> int:
    """+1 if a positive duty turns the calibrated shaft angle forward, -1 if backward (rev 1:
    -1 on every branch). The motor polarity and the magnet/sensor orientation are independent,
    so this comes from the shaft run (segment 0 = positive duty), never from an assumption."""
    for s in shaft_cal.get("segments", []):
        if s.get("segment") == 0 and abs(s.get("turns", 0.0)) > 0.5:
            return 1 if s["turns"] > 0 else -1
    raise ValueError("the shaft calibration has no forward run: re-run the shaft calibration")


def shaft_angle_deg(samples, b, kb, shaft_cal, ang_lsb) -> np.ndarray:
    if shaft_cal:
        x = np.array([s[f"{b}s_x"] for s in samples], float) * kb
        z = np.array([s[f"{b}s_z"] for s in samples], float) * kb
        return np.degrees(calib.apply_shaft(x, z, shaft_cal))
    return np.array([s[f"{b}s_a"] for s in samples], float) / ang_lsb


# ------------------------------------------------------------------------------ upload
def upload_lines(branch: str, shaft: dict | None = None, plat: dict | None = None,
                 force: dict | None = None) -> list[str]:
    """Commands that load calibration parts into the device; 'commit' validates and saves
    them (parts not sent are kept, except that a new shaft invalidates the platform)."""
    b = branch
    lines = []
    if shaft:
        e = shaft["ellipse"]
        lines.append(f"cal {b} shaft {e['xc']:.5f} {e['zc']:.5f} {e['a']:.5f} {e['b']:.5f} {e['rot']:.6f}")
        lut = np.clip(np.round(np.asarray(shaft["lut_corr_deg"]) * 100), -32767, 32767).astype(int)
        if len(lut) != 256:
            raise ValueError("shaft LUT must have 256 points")
        for i in range(0, 256, 32):
            lines.append(f"cal {b} lut {i} " + " ".join(str(v) for v in lut[i:i + 32]))
    if plat:
        if plat.get("shaft_angle_source") != "calibrated":
            raise ValueError("platform calibration was made without a shaft calibration; re-run it")
        mm = np.asarray(plat["table_cord_mm"], float)
        sig = np.asarray(plat["table_signal_mT"], float).copy()
        for i in range(1, len(sig)):                              # strictly increasing, and still
            sig[i] = max(sig[i], sig[i - 1] + 1e-4)               # after printing with 5 decimals
        ax, ce = plat["axis"], plat["center_mT"]
        if "angle_sign" not in plat:
            raise ValueError("platform calibration from before the angle-direction fix (2026-12-12): "
                             "its cord axis may be mirrored; re-run it")
        lines.append(f"cal {b} plat {int(plat['tension_sign'])} {ax[0]:.6f} {ax[1]:.6f} {ax[2]:.6f} "
                     f"{ce[0]:.5f} {ce[1]:.5f} {ce[2]:.5f} {plat['top_angle_deg']:.4f} "
                     f"{plat['travel_mm']:.4f} {len(mm)} {int(plat['angle_sign'])}")
        for i in range(0, len(mm), 10):
            pairs = " ".join(f"{m:.4f} {s:.5f}" for m, s in zip(mm[i:i + 10], sig[i:i + 10]))
            lines.append(f"cal {b} tab {i} {pairs}")
    if force:
        fp = force.get("from_pressure")
        if not fp:
            raise ValueError("no pressure -> force table (too little force range in the run?)")
        lines.append(f"cal {b} force {len(fp['x'])}")
        for i in range(0, len(fp["x"]), 8):
            pairs = " ".join(f"{x:.3f} {n:.4f}" for x, n in zip(fp["x"][i:i + 8], fp["N"][i:i + 8]))
            lines.append(f"cal {b} fp {i} {pairs}")
    if not lines:
        raise ValueError("nothing to upload")
    lines.append(f"cal {b} commit")
    return lines


def upload(dev, branch: str, shaft: dict | None = None, plat: dict | None = None,
           force: dict | None = None) -> str:
    r = None
    for ln in upload_lines(branch, shaft, plat, force):
        r = dev.command(ln, timeout=3.0, check=False)
        if not r.ok:
            raise RuntimeError(f"{ln.split(' ')[2]}: {r.status}")
    return r.status


# ------------------------------------------------------------------------------ force
FAULT_BREAKAWAY = 0x02                             # ctrl.h CF_BREAKAWAY (stream column <b>_fault)


def _ctrl_status(dev, b: str) -> dict:
    r = dev.command("ctrl", timeout=3.0, check=False)
    for ln in r.lines:
        if ln.startswith(b + " "):
            return dict(t.split("=", 1) for t in ln.split()[1:] if "=" in t)
    return {}


def _run_force(self, b: str, step_mm: float, settle_s: float, avg_s: float, f_max: float,
               p_max: float, read_force) -> dict:
    """Scale calibration: rubber on a scale under the head of branch b, device fixed.
    read_force(seconds) -> mean scale force (N) over the last seconds; raises if not valid."""
    kp = lambda: self.dev.scale.get("p_lsb_per_hpa", 2048.0)
    self.coll.reset()
    self.cmd("stream on")
    self.coll.active = True
    self.cmd(f"cal {b} force off")                 # the old force calibration must not act now
    self.cmd(f"ctrl {b} pos 0")
    self.sleep(2.0)
    st = _ctrl_status(self.dev, b)
    travel = float(st.get("travel", 6.0) or 6.0)

    def window(seconds):
        samples, _ = self.coll.snapshot()
        w = samples[-max(1, int(200 * seconds)):]
        p = np.mean([sum(x[f"p{b}{i}"] for i in (1, 2, 3)) / 3 / kp() for x in w])
        sv = [(x[f"{b}_xs"] - x[f"{b}_xp"]) / 100.0 for x in w
              if x.get(f"{b}_xs", -32768) != -32768 and x.get(f"{b}_xp", -32768) != -32768]
        return p, (float(np.mean(sv)) if sv else float("nan"))

    def check_fault():
        f = _ctrl_status(self.dev, b).get("fault", "-")
        if f not in ("-", ""):
            hint = {"breakaway": "the protection platform lifted and the unwind could not bring it back, or "
                                 "the normal cord stretch is above the threshold (ctrl set brk <mm>)",
                    "stall": "the motor could not reach the position at the duty cap: ctrl set dmax, "
                             "or lower the stop force"}
            raise RuntimeError(f"fault '{f}' during the run" + "".join(
                f" ({h})" for k, h in hint.items() if k in f.split(",")))

    self.cmd("ctrl zero")
    self.sleep(1.0)
    p0, _ = window(0.5)
    f0 = read_force(1.0)                           # head not touching: whatever the scale reads is its zero
    self.log(f"scale at the start (subtracted): {f0:.3f} N")
    pts = []

    def lifted(i0):
        """The protection platform lifted during the step: the device flags a breakaway and
        unwinds until it is back on its magnets (fault cleared then, branch idle), so look
        at the stream, not only at the status afterwards."""
        samples, _ = self.coll.snapshot()
        return any(int(x.get(f"{b}_fault", 0)) & FAULT_BREAKAWAY for x in samples[i0:])

    def wait_unwound(timeout=10.0):
        """Until the device is done unwinding (breakaway no longer flagged in the stream)."""
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            self.sleep(0.2, b)
            samples, _ = self.coll.snapshot()
            if samples and not int(samples[-1].get(f"{b}_fault", 0)) & FAULT_BREAKAWAY:
                return
        check_fault()                              # latched (the unwind gave up): says why
        raise RuntimeError("the platform did not come back down after lifting")

    def measure(pos, up):
        """One step; None if the platform lifted (the point is not used)."""
        i0 = self.coll.mark()
        self.cmd(f"ctrl {b} pos {pos:.3f}")
        self.sleep(settle_s, b)
        check_fault()
        p, sv = window(avg_s)
        f = read_force(avg_s)                      # same time window as the pressure
        if lifted(i0):
            self.log(f"x={pos:.2f} mm  platform lifted (cord unwound until it was back): point not used")
            return None
        pts.append((p - p0, sv, f - f0, up))
        self.log(f"x={pos:.2f} mm  p={p - p0:7.2f} hPa  stretch={sv:.3f} mm  F={f - f0:.3f} N")
        return p - p0, f - f0

    stopped_by = None
    try:
        positions, pos = [], 0.0
        while pos + step_mm <= travel - 0.2:
            pos += step_mm
            m = measure(pos, True)
            if m is None:
                # more force than the platform magnets hold: the end of the range. Going on
                # would only lift it again; release from the last good step instead.
                stopped_by = f"platform lifted at {pos:.2f} mm"
                self.log(f"stopping the press: {stopped_by}, releasing from the last good step")
                wait_unwound()
                break
            positions.append(pos)
            p, f = m
            if f >= f_max or p >= p_max:
                break
        for pos in reversed([0.0] + positions[:-1]):
            measure(pos, False)
    finally:
        self.dev.command(f"ctrl {b} pos 0", check=False)
        self.coll.active = False
    arr = np.array([(a, s_, f, u) for a, s_, f, u in pts], dtype=object)
    res = calib.force_calibration(arr[:, 0].astype(float), arr[:, 1].astype(float),
                                  arr[:, 2].astype(float), arr[:, 3].astype(bool))
    res.update({"branch": b, "step_mm": step_mm, "settle_s": settle_s, "travel_mm": travel,
                "stopped_by": stopped_by,
                # raw steps (hPa, stretch mm, N, pressing), so the file can be refit later
                "steps": [[round(float(a), 3), round(float(s_), 4), round(float(f), 4), bool(u)]
                          for a, s_, f, u in pts]})
    return res


def _run_sweep(self, branches: list[str], mode: str, levels: list[float], settle_s: float,
               record_s: float, csv_path: str | None = None) -> dict:
    """Hold each level (force N or pressure hPa) on the selected branches, record the
    pulse, and compute the amplitude per sensor. Returns the curves amplitude vs level."""
    kp = lambda: self.dev.scale.get("p_lsb_per_hpa", 2048.0)
    self.coll.reset()
    self.cmd("stream on")
    self.coll.active = True
    rows = []
    try:
        for li, lev in enumerate(levels):
            for b in branches:
                self.cmd(f"ctrl {b} {mode} {lev:g}")
            self.coll.phase = None
            self.log(f"level {lev:g} {'N' if mode == 'force' else 'hPa'}: settling {settle_s:.0f} s")
            self.sleep(settle_s)
            i0 = self.coll.mark()
            self.coll.phase = f"L{li}"
            self.sleep(record_s)
            samples, _ = self.coll.snapshot()
            seg = samples[i0:]
            row = {"level": lev}
            for b in branches:
                fe = [x[f"{b}_f"] / 100.0 for x in seg if x.get(f"{b}_f", -32768) != -32768]
                row[f"{b}_force_N"] = float(np.mean(fe)) if fe else None
                for i in (1, 2, 3):
                    m = calib.pulse_metrics(np.array([x[f"p{b}{i}"] for x in seg], float) / kp(), 200.0)
                    row[f"{b}{i}"] = m
            rows.append(row)
            amps = "  ".join(f"{b}: " + "/".join(f"{row[f'{b}{i}']['amp_Pa']:.0f}" for i in (1, 2, 3))
                             for b in branches)
            self.log(f"level {lev:g}: amplitude Pa {amps}")
    finally:
        for b in branches:
            self.dev.command(f"ctrl {b} pos 0", check=False)
        self.coll.active = False
        self.coll.phase = None
    samples, labels = self.coll.snapshot()
    if csv_path and samples:
        import csv as _csv
        with open(csv_path, "w", newline="") as f:
            w = _csv.writer(f)
            w.writerow(["# " + " ".join(f"{k}={v:g}" for k, v in self.dev.scale.items())
                        + f" mode={mode} levels=" + ",".join(f"{x:g}" for x in levels)])
            w.writerow(["segment"] + list(samples[0].keys()))
            for x, lb in zip(samples, labels):
                w.writerow([lb or ""] + list(x.values()))
    best = {}
    for b in branches:
        amps = [max(r[f"{b}{i}"]["amp_Pa"] for i in (1, 2, 3)) for r in rows]
        k = int(np.argmax(amps))
        lane = max((1, 2, 3), key=lambda i: rows[k][f"{b}{i}"]["amp_Pa"])
        best[b] = {"level": rows[k]["level"], "amp_Pa": amps[k], "sensor": f"{b}{lane}"}
    return {"type": "sweep", "mode": mode, "branches": branches, "levels": levels,
            "rows": rows, "best": best, "csv": csv_path}


Runner.run_force = _run_force
Runner.run_sweep = _run_sweep


# ------------------------------------------------------------------------------ files
def save(res: dict) -> str:
    os.makedirs(CALIB_DIR, exist_ok=True)
    path = os.path.join(CALIB_DIR, f"{res['branch']}_{res['type']}_{time.strftime('%Y%m%d_%H%M%S')}.json")
    with open(path, "w", encoding="utf-8") as f:
        json.dump(calib.to_json(res), f, indent=1)
    if res.get("type") == "shaft" and "_t" in res:     # raw samples, to re-fit or inspect later
        raw = np.column_stack([res["_t"], res["_x"], res["_y"], res["_z"], res["_seg"], res["_used"]])
        np.savetxt(path[:-5] + "_raw.csv", raw, delimiter=",", fmt=["%.6f", "%.4f", "%.4f", "%.4f", "%d", "%d"],
                   header="t_s,x_mT,y_mT,z_mT,run,used", comments="")
    return os.path.normpath(path)


def refit_shaft_raw(path: str) -> dict:
    """Shaft fit again from a saved *_shaft_*_raw.csv (e.g. after a change of the method)."""
    d = np.loadtxt(path, delimiter=",", skiprows=1, ndmin=2)
    t, x, y, z, seg = d[:, 0], d[:, 1], d[:, 2], d[:, 3], d[:, 4].astype(int)
    res = calib.shaft_calibration(t, x, z, seg)
    res.update({"_t": t, "_x": x, "_y": y, "_z": z, "_seg": seg})
    return res


def load_latest(branch: str, kind: str) -> tuple[dict | None, str | None]:
    files = sorted(glob.glob(os.path.join(CALIB_DIR, f"{branch}_{kind}_*.json")))
    if not files:
        return None, None
    with open(files[-1], encoding="utf-8") as f:
        return json.load(f), os.path.normpath(files[-1])
