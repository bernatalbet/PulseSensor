#!/usr/bin/env python3
"""PulseSensor control panel: connection, status, sensor settings, motors,
live plots (pressure / pulse / pulse matrix / magnetic / IMU), CSV recording, console.

    python ps_gui.py
"""
from __future__ import annotations

import csv
import math
import json
import os
import re
import sys
import threading
import time
from collections import deque

import numpy as np
import pyqtgraph as pg
from pyqtgraph.Qt import QtCore, QtGui, QtWidgets

from pulsesensor import Device, Reply, calib, calrun
from pulsesensor.link import DEFAULT_HOST, ESPRESSIF_VID, host_url, known_devices, remember_device
from scale_panel import ScalePanel, is_scale_port
from status_panel import StatusPanel, known, missing
from wifi_panel import WifiPanel

import serial.tools.list_ports

LANES = [f"{b}{i}" for b in "ABC" for i in (1, 2, 3)]
MODES = {0: "idle", 1: "pos", 2: "press", 3: "RETENSION", 4: "RELIEF", 5: "force", 6: "probe", 7: "wave", 8: "UNWIND"}
M_UNWIND, F_BREAKAWAY = 8, 0x02
FAULTS = ["slack", "breakaway", "stall", "overpress", "nocal", "sensor", "range", "wdt"]
FAULT_TEXT = {"slack": "loose cord", "breakaway": "arm not following the cord", "stall": "motor did not turn",
              "overpress": "too much pressure", "nocal": "not calibrated", "sensor": "sensor error",
              "range": "stroke limit / bottom reached", "wdt": "host silent"}
BRANCHES = "ABC"
BAT_LOW_MV = 3500       # the device LED turns red here too
ARM_DOWN_MM = 0.3       # an arm further out than this is not parked
LOST_S = 6.0            # WiFi: no data for this long = connection lost
PEN = ["#e6550d", "#3182bd", "#31a354"]
PITCH_MM = 3.3                         # sensor pitch across the artery (docs/System.md)
POS_MM = np.array([-PITCH_MM, 0.0, PITCH_MM])   # sensor 1, 2, 3 of a branch
PULSE_WIN_S = 3.0                      # window for the pulse fit (same as the pulse matrix)
PULSE_MIN_COH = 0.7                    # below this the 3 sensors do not see one common pulse
pg.setConfigOptions(antialias=False)   # antialiased wide lines are Qt's slowest path


def upstroke_ratio(p: np.ndarray) -> float:
    """Steepest rise / steepest fall of a pulse (lightly smoothed). An arterial pulse rises much
    faster than it falls, so > 1 = upright, < 1 = upside down."""
    d = np.diff(np.convolve(p, np.ones(5) / 5, "valid"))
    lo = -np.percentile(d, 1)
    return float(np.percentile(d, 99) / lo) if lo > 0 else math.inf


def branch_fit(ac: np.ndarray, prev_g: np.ndarray | None = None):
    """Rank-1 fit of one branch: s_i(t) ~ g_i * p(t). The 3 sensors of a branch are 3.3 mm apart
    across the artery, so they see the same pulse at the same time, only with a different gain
    (how much of the artery each one sits on). The first singular vector of the 3 x N AC window
    gives those gains. It weighs each sensor by the part of its signal that is correlated with
    the others, so noise or a sensor that only drifts does not count as pulse.
    A sensor can see the pulse inverted (the branch pad rocks: the artery lifts one edge, the
    other goes down), so the sign of the fit cannot come from a majority of the sensors: it is
    set so that the common pulse rises steeply (upstroke_ratio); when the shape does not tell
    (motion, noise), it keeps the orientation of prev_g.
    Returns (g, coherence): g = rms pulse per sensor (hPa, < 0 = inverted), coherence = share of
    the AC energy that the common pulse explains (1 = one pulse only, ~1/3 = nothing common)."""
    x = ac - ac.mean(axis=1, keepdims=True)
    u, sv, vt = np.linalg.svd(x, full_matrices=False)
    tot = float((sv ** 2).sum())
    if tot <= 0 or not np.isfinite(tot):
        return None, 0.0
    g = u[:, 0] * sv[0] / math.sqrt(x.shape[1])
    r = upstroke_ratio(vt[0])
    if r > 1.2:
        flip = False
    elif r < 1 / 1.2:
        flip = True
    elif prev_g is not None:
        flip = g @ prev_g < 0
    else:
        flip = g.sum() < 0
    return (-g if flip else g), float(sv[0] ** 2 / tot)


def artery_position(g: np.ndarray) -> float:
    """Centroid of the pulse gains, mm (0 = middle sensor). A sensor that sees the pulse
    inverted does not pull the result. Exact for the linear crossover seen with a bar."""
    gp = np.clip(g, 0.0, None)
    s = gp.sum()
    return float(gp @ POS_MM / s) if s > 0 else math.nan


INVERTED_FRAC = 0.2     # a gain below -this x the largest |gain| = that sensor sees the pulse inverted


def inverted_sensors(g: np.ndarray) -> list[int]:
    """Sensors (1..3) that see the pulse clearly upside down: the pad tilts, the artery lifts the
    other edge. Small negative gains are noise and do not count."""
    m = float(np.abs(g).max())
    return [i + 1 for i in range(3) if m > 0 and g[i] < -INVERTED_FRAC * m]


def pulse_weights(g: np.ndarray) -> np.ndarray | None:
    """Weights that make one pulse out of the 3 AC signals: least squares on the sensors that see
    the pulse upright only. An inverted sensor gets weight 0: its waveform is the pad's tilt,
    shaped by the pad's mechanics (no dicrotic notch), and would distort the pulse shape.
    The pulse comes out in hPa of the strongest sensor. None: no upright sensor."""
    gp = np.clip(g, 0.0, None)
    if gp.max() <= 0:
        return None
    h = gp / gp.max()
    return h / (h @ h)


def artery_text(g: np.ndarray, pos: float) -> str:
    """Artery position for the title. With an inverted sensor the pad tilts away from the artery:
    when the strongest sensor is an outer one, the artery is at or beyond it, past what the
    centroid (never outside the sensors) can show, so no mm figure is given then."""
    if not np.isfinite(pos):
        return "no common pulse"
    inv = inverted_sensors(g)
    if not inv:
        return f"artery {pos:+.1f} mm"
    which = " + ".join(f"sensor {i}" for i in inv) + " inverted"
    k = int(np.argmax(g)) + 1
    if k in (1, 3) and all(i != k for i in inv):
        return f"artery at or beyond sensor {k} ({which}: pad tilting)"
    return f"artery {pos:+.1f} mm ({which}: pad tilting)"


AXIS_W = 56             # px of the left axis of a live plot (fits tick labels like "-1234.5")
AXIS_LABEL_W = 20       # px more when the axis has a label (e.g. "hPa")


def title_sets_no_width(label):
    """pyqtgraph makes a title's text width the minimum and preferred width of its plot, so a
    title that changes length (live values) resizes the layout column and squeezes the plots
    beside it. Keep only its height: the text is centred and may run past the plot if too long."""
    orig = label.updateMin

    def update_min():
        orig()
        label.setMinimumWidth(0)
        for k, (_, h) in list(label._sizeHint.items()):      # pyqtgraph 0.14 internals
            if k != QtCore.Qt.SizeHint.MaximumSize:
                label._sizeHint[k] = (0, h)
        label.updateGeometry()

    label.updateMin = update_min
    update_min()


def live_plot(gl, ylabel: str | None = None, **kw):
    """Streaming plot: draw only what is visible, at most ~2 points per pixel column.
    Its size does not follow its content, so the layout stays put while values change: the
    title (live text) sets no width, and the left axis has a fixed width (left to itself it
    sizes to the widest tick label, "98" -> "100")."""
    p = gl.addPlot(**kw)
    title_sets_no_width(p.titleLabel)
    p.setClipToView(True)
    p.setDownsampling(auto=True, mode="peak")    # peak keeps the pulse extremes
    if ylabel:
        p.setLabel("left", ylabel)
    p.getAxis("left").setWidth(AXIS_W + (AXIS_LABEL_W if ylabel else 0))
    return p


class Bridge(QtCore.QObject):
    """Carries command replies from worker threads to the GUI thread."""
    reply = QtCore.Signal(object, object, str, bool)    # callback, Reply | Exception, cmd, quiet
    cal_log = QtCore.Signal(str)
    cal_done = QtCore.Signal(str, object, str)          # kind, result | None, saved path
    opened = QtCore.Signal(object)                      # Device | Exception
    lost = QtCore.Signal(object, str)                   # device, reason
    stored = QtCore.Signal()                            # the device's calibration changed


class PastAverage:
    """y minus the mean of its last n samples (this one included), one sample at a time. Only
    past data is used, so a value, once computed, never changes. With several beats in the
    window the pulse is kept and only the slow trend (hold-down, breathing, drift) goes."""

    def __init__(self, n: int, history=()):
        self.n, self.win, self.sum, self.k = max(1, n), deque(), 0.0, 0
        for v in history:
            self.push(v)

    def push(self, v: float) -> float:
        self.win.append(v)
        self.sum += v
        if len(self.win) > self.n:
            self.sum -= self.win.popleft()
        self.k += 1
        if self.k % 20000 == 0:                   # no rounding drift on long runs
            self.sum = math.fsum(self.win)
        return v - self.sum / len(self.win)


class MainWindow(QtWidgets.QMainWindow):
    def __init__(self):
        super().__init__()
        self.setWindowTitle("PulseSensor")
        self.resize(1500, 950)
        self.dev: Device | None = None
        self.pending: deque = deque()
        self.streaming = False
        self.rate = 200                 # fixed sampling rate of the device
        self.flagged = 0
        self.last_flags = 0
        self.rec_file = None
        self.rec_writer = None
        self.bridge = Bridge()
        self.bridge.reply.connect(self._on_reply)
        self.bridge.cal_log.connect(lambda t: self.cal_log.appendPlainText(t))
        self.bridge.cal_done.connect(self._cal_finished)
        self.bridge.stored.connect(self.read_health)
        self.bridge.opened.connect(self._opened)
        self.bridge.lost.connect(self._on_lost)
        self.connecting = False
        self.cal_busy = False
        self.coll = calrun.Collector()
        self.cal_stop = threading.Event()
        self.cal_thread = None
        self._alloc(10.0)
        self._pulse_reset()
        self._ac_reset()
        self.dev_widgets: list = []     # only usable with a device connected
        self.health: dict = {}          # what the device has stored (read_health)
        self.ctrl_seen: dict = {}       # last (mode, fault) per branch, to report changes
        self._build_ui()
        self._enable_device_ui(False)

        self.plot_timer = QtCore.QTimer(self, timeout=self._update_plots)
        self.plot_timer.start(50)
        self.status_timer = QtCore.QTimer(self, timeout=self._poll_status)
        self.status_timer.start(2000)

    # ------------------------------------------------------------------ data
    def _alloc(self, window_s: float):
        n = max(10, int(self.rate * window_s))
        keys = ["t"] + LANES + [f"{ln}_ac" for ln in LANES] + [f"{b}{r}_{a}" for b in BRANCHES for r in "sp" for a in "xyz"] \
            + [f"{b}s_ang" for b in BRANCHES] + ["ax", "ay", "az", "gx", "gy", "gz"] \
            + [f"{b}_{k}" for b in BRANCHES for k in ("xs", "xp", "duty", "pm", "f", "pulse", "vpos")]
        self.ctrl_state = {b: (0, 0) for b in BRANCHES}           # latest (mode, fault)
        self.buf = {k: deque(maxlen=n) for k in keys}

    def _clear_plots(self):
        while self.pending:                 # still belongs to a running recording
            self._ingest(self.pending.popleft())
        self._alloc(self.win_sb.value())
        self._pulse_reset()
        self._ac_reset()
        for c in (c for d in (self.p_curves, self.u_curves, self.m_curves, self.i_curves, self.k_curves)
                  for c in d.values()):
            c.setData([], [])
            c.getViewBox().enableAutoRange()

    def _clear_plots_soon(self):
        """After a change in the device: samples from before it are still on their way."""
        QtCore.QTimer.singleShot(300, self._clear_plots)

    def _set_window(self, seconds: float):
        old = self.buf
        self._alloc(seconds)
        for k, d in old.items():
            self.buf[k].extend(d)           # keep what is already plotted

    def _ac_n(self) -> int:
        w = self.ac_win.value() if hasattr(self, "ac_win") else 5.0
        return max(3, int(self.rate * w))

    def _ac_reset(self, history: bool = False):
        """Pulse view filters. history: refill them from the plotted data (window changed)."""
        n = self._ac_n()
        self.ac = {}
        for ln in LANES:
            if history:
                f = PastAverage(n)
                ac = [f.push(v) for v in self.buf[ln]]
                self.buf[f"{ln}_ac"].clear()
                self.buf[f"{ln}_ac"].extend(ac)
                self.ac[ln] = f
            else:
                self.ac[ln] = PastAverage(n)
        if history:                         # the branch pulse is made from the AC
            for br in BRANCHES:
                x = np.vstack([np.fromiter(self.buf[f"{br}{i}_ac"], float) for i in (1, 2, 3)])
                self.buf[f"{br}_pulse"].clear()
                self.buf[f"{br}_pulse"].extend(self.pw[br] @ x)

    def _pulse_reset(self):
        """Branch pulse fit: weights that combine the 3 AC signals into one, artery position."""
        self.pw = {br: np.full(3, 1 / 3) for br in BRANCHES}
        self.vpos = {br: math.nan for br in BRANCHES}
        self.pfit = {br: (None, 0.0) for br in BRANCHES}
        self.pfit_t = 0.0

    def _pulse_fit(self):
        """Refit each branch on the last PULSE_WIN_S. New samples use the new weights; what is
        already drawn keeps the weights it was made with."""
        n = int(PULSE_WIN_S * self.rate)
        if len(self.buf["t"]) < n:
            return
        for br in BRANCHES:
            ac = np.vstack([np.fromiter(self.buf[f"{br}{i}_ac"], float)[-n:] for i in (1, 2, 3)])
            g, coh = branch_fit(ac, self.pfit[br][0])
            self.pfit[br] = (g, coh)
            if g is None or coh < PULSE_MIN_COH:
                self.vpos[br] = math.nan    # keep the last weights: no common pulse to fit
                continue
            w = pulse_weights(g)
            if w is not None:
                self.pw[br] = w
            self.vpos[br] = artery_position(g)

    def _ingest(self, s):
        if s["t_us"] == 0:                  # first one after a start (older firmware): no valid time
            return
        sc = self.dev.scale if self.dev else {}
        kp = sc.get("p_lsb_per_hpa", 2048.0)
        kb = sc.get("mag_mT_full_scale", 133.0) / 32768.0
        ka = sc.get("acc_mg_per_lsb", 0.122) / 1000.0
        kg = sc.get("gyr_mdps_per_lsb", 17.5) / 1000.0
        kang = sc.get("ang_lsb_per_deg", 16.0)
        b = self.buf
        b["t"].append(s["t_us"] / 1e6)
        for ln in LANES:
            v = s["p" + ln] / kp
            b[ln].append(v)
            b[f"{ln}_ac"].append(self.ac[ln].push(v))
        for br in BRANCHES:
            for r in "sp":
                for a in "xyz":
                    b[f"{br}{r}_{a}"].append(s[f"{br}{r}_{a}"] * kb)
            b[f"{br}s_ang"].append(s[f"{br}s_a"] / kang)
        for k in ("ax", "ay", "az"):
            b[k].append(s[k] * ka)
        for k in ("gx", "gy", "gz"):
            b[k].append(s[k] * kg)
        for br in BRANCHES:
            if f"{br}_xs" in s:
                xs, xp = s[f"{br}_xs"], s[f"{br}_xp"]
                b[f"{br}_xs"].append(np.nan if xs == -32768 else xs / 100.0)
                b[f"{br}_xp"].append(np.nan if xp == -32768 else xp / 100.0)
                b[f"{br}_duty"].append(s[f"{br}_duty"])
                fv = s.get(f"{br}_f", -32768)
                b[f"{br}_f"].append(np.nan if fv == -32768 else fv / 100.0)
                self.ctrl_state[br] = (s[f"{br}_mode"], s[f"{br}_fault"])
                if self.ctrl_seen.get(br, (0, 0)) != self.ctrl_state[br]:
                    self._ctrl_event(br, self.ctrl_seen.get(br, (0, 0)), self.ctrl_state[br])
                    self.ctrl_seen[br] = self.ctrl_state[br]
            else:
                for k in ("xs", "xp", "duty", "f"):
                    b[f"{br}_{k}"].append(np.nan)
            b[f"{br}_pm"].append(sum(s[f"p{br}{i}"] for i in (1, 2, 3)) / 3 / kp)
            w = self.pw[br]
            b[f"{br}_pulse"].append(w[0] * b[f"{br}1_ac"][-1] + w[1] * b[f"{br}2_ac"][-1] + w[2] * b[f"{br}3_ac"][-1])
            b[f"{br}_vpos"].append(self.vpos[br])
        if s.flags:
            self.flagged += 1
            self.last_flags = s.flags
        if self.rec_writer:
            if not self.rec_header:         # now the scale and the columns are known
                self.rec_header = True
                self._write_rec_header()
            self.rec_writer.writerow(s.values())

    # ------------------------------------------------------------------ UI
    def _build_ui(self):
        # --- toolbar
        tb = self.addToolBar("main")
        tb.setMovable(False)
        self.port_cb = QtWidgets.QComboBox(minimumWidth=230, editable=True)
        self.port_cb.setToolTip("COM port (USB), or tcp://<device name>.local:3333 for WiFi (set it up over USB with the WiFi button)")
        tb.addWidget(self.port_cb)
        tb.addAction("↻", lambda: self._refresh_ports())
        self.btn_conn = QtWidgets.QPushButton("Connect", clicked=self._toggle_connect)
        tb.addWidget(self.btn_conn)
        self.wifi = WifiPanel(self)
        self.wifi.use_wifi.connect(self._switch_to_wifi)
        tb.addWidget(QtWidgets.QPushButton("WiFi...", clicked=lambda: (self.wifi.show(), self.wifi.raise_())))
        self.status = StatusPanel(self)
        self.status.open_calib.connect(lambda: (self.tabs.setCurrentWidget(self.calib_w), self.raise_()))
        self.btn_status = QtWidgets.QPushButton("Device status", clicked=lambda: (self.status.show(), self.status.raise_()))
        self.btn_status.setToolTip("Calibrations stored in the device, what is missing, and the control state")
        tb.addWidget(self._needs_dev(self.btn_status))
        tb.addSeparator()
        self.btn_rail = QtWidgets.QPushButton("Rail ON", checkable=True, toggled=self._toggle_rail)
        tb.addWidget(self._needs_dev(self.btn_rail))
        self.btn_stream = QtWidgets.QPushButton("Start stream", checkable=True, toggled=self._toggle_stream)
        tb.addWidget(self._needs_dev(self.btn_stream))
        tb.addWidget(QtWidgets.QLabel("  200 Hz fixed   "))
        self.lbl_bat = QtWidgets.QLabel()
        self.lbl_bat.setToolTip("Battery voltage (while charging over USB it reads higher). Recorded as vbat_mv")
        tb.addWidget(self.lbl_bat)
        self._show_battery(0)
        tb.addWidget(QtWidgets.QLabel("   Plot time span "))
        self.win_sb = QtWidgets.QDoubleSpinBox(minimum=2, maximum=120, value=10, suffix=" s")
        self.win_sb.setToolTip("Seconds shown in the live plots. It does not affect the recording.")
        self.win_sb.valueChanged.connect(self._set_window)
        tb.addWidget(self.win_sb)
        self.chk_rec = QtWidgets.QCheckBox("Record CSV", toggled=self._toggle_record)
        self.chk_rec.setToolTip("Save every received sample (all columns, raw units, 200 Hz) while checked")
        tb.addWidget(self._needs_dev(self.chk_rec))
        self._refresh_ports()

        self.lbl_status = QtWidgets.QLabel("disconnected")
        self.statusBar().addWidget(self.lbl_status, 1)
        self.lbl_flags = QtWidgets.QLabel("")
        self.statusBar().addPermanentWidget(self.lbl_flags)

        # --- left: controls
        ctl = self._needs_dev(QtWidgets.QWidget())
        cl = QtWidgets.QVBoxLayout(ctl)
        cl.addWidget(self._ctrl_box())
        cl.addWidget(self._sensor_box())
        cl.addWidget(self._motor_box())
        cl.addWidget(self._diag_box())
        cl.addStretch(1)
        scroll = QtWidgets.QScrollArea(widgetResizable=True)
        scroll.setWidget(ctl)
        scroll.setMinimumWidth(330)
        dock = QtWidgets.QDockWidget("Controls", self)
        dock.setWidget(scroll)
        dock.setFeatures(QtWidgets.QDockWidget.DockWidgetFeature.NoDockWidgetFeatures)
        self.addDockWidget(QtCore.Qt.DockWidgetArea.LeftDockWidgetArea, dock)

        # --- top: why most of the window is disabled
        self.lbl_hint = QtWidgets.QLabel("Not connected: choose the port above and press Connect.")
        self.lbl_hint.setStyleSheet("font-weight: bold; color: #e6820d; padding: 4px;")
        # --- center: tabs
        self.tabs = QtWidgets.QTabWidget()
        center = QtWidgets.QWidget()
        cv = QtWidgets.QVBoxLayout(center)
        cv.setContentsMargins(0, 0, 0, 0)
        cv.addWidget(self.lbl_hint)
        cv.addWidget(self.tabs, 1)
        self.setCentralWidget(center)
        self.press_w = self._pressure_tab()
        self.tabs.addTab(self.press_w, "Pressure")
        self.pulse_w = self._pulse_tab()
        self.tabs.addTab(self.pulse_w, "Pulse")
        self.mtx_w = self._matrix_tab()
        self.tabs.addTab(self.mtx_w, "Pulse matrix")
        self.mag_w = self._mag_tab()
        self.tabs.addTab(self.mag_w, "Magnetic")
        self.imu_w = self._imu_tab()
        self.tabs.addTab(self.imu_w, "IMU")
        self.ctrl_w = self._ctrl_tab()
        self.tabs.addTab(self.ctrl_w, "Control")
        self.tabs.addTab(self._sweep_tab(), "Pulse sweep")
        self.calib_w = self._calib_tab()
        self.tabs.addTab(self.calib_w, "Calibration")
        self.console_w = self._console_tab()
        self.tabs.addTab(self.console_w, "Console")

    def _sensor_box(self):
        g = QtWidgets.QGroupBox("Sensors")
        f = QtWidgets.QFormLayout(g)
        self.fs_cb = QtWidgets.QComboBox()
        self.fs_cb.addItems(["4060", "1260"])
        f.addRow("Pressure range (hPa)", self.fs_cb)
        self.avg_cb = QtWidgets.QComboBox()
        self.avg_cb.addItems(["4", "8", "16", "32"])     # conversion must end within the 5 ms slot
        self.avg_cb.setCurrentText("8")
        tip = ("Internal readings averaged inside each sample. The rate stays 200 Hz: more averaging only "
               "means less noise (and a little more battery).")
        self.avg_cb.setToolTip(tip)
        f.addRow("Pressure averaging", self.avg_cb)
        self.mavg_cb = QtWidgets.QComboBox()
        self.mavg_cb.addItems(["1x", "2x", "4x", "8x", "16x", "32x"])
        self.mavg_cb.setCurrentText("8x")
        self.mavg_cb.setToolTip(tip)
        f.addRow("Magnetic averaging", self.mavg_cb)
        f.addRow(QtWidgets.QPushButton("Apply", clicked=self._apply_sensors))
        return g

    def _ctrl_box(self):
        g = QtWidgets.QGroupBox("Control (needs calibration + stream)")
        grid = QtWidgets.QGridLayout(g)
        self.c_pos, self.c_press, self.c_force, self.c_lbl = {}, {}, {}, {}
        # per branch: status line / pos + press / force / stop, clear, rewind (4 columns: narrow dock)
        for r, b in enumerate(BRANCHES):
            y = 4 * r
            lbl = QtWidgets.QLabel(f"{b}: -", wordWrap=True)     # fault text must not widen the panel
            lbl.setMinimumWidth(60)
            lbl.setToolTip("cord: how far the motor has wound the cord (spool angle sensor)\n"
                           "arm: where the arm really is (arm sensor)\n"
                           "0 mm = top, positive = towards the wrist. Both should be nearly equal:\n"
                           "cord smaller = loose cord (Rewind), cord larger = the arm does not follow\n"
                           "(the device unwinds by itself until they agree)")
            self.c_lbl[b] = lbl
            grid.addWidget(lbl, y, 0, 1, 4)
            pos = QtWidgets.QDoubleSpinBox(minimum=0, maximum=8, value=1.0, singleStep=0.1, decimals=2, suffix=" mm")
            prs = QtWidgets.QDoubleSpinBox(minimum=0, maximum=1000, value=50, singleStep=5, decimals=0, suffix=" hPa")
            frc = QtWidgets.QDoubleSpinBox(minimum=0, maximum=20, value=1.0, singleStep=0.1, decimals=2, suffix=" N")
            self.c_pos[b], self.c_press[b], self.c_force[b] = pos, prs, frc
            grid.addWidget(pos, y + 1, 0)
            grid.addWidget(QtWidgets.QPushButton("Pos", clicked=lambda _=0, b=b: self.move(
                f"ctrl {b} pos {self.c_pos[b].value():.3f}")), y + 1, 1)
            grid.addWidget(prs, y + 1, 2)
            grid.addWidget(QtWidgets.QPushButton("Press", clicked=lambda _=0, b=b: self.move(
                f"ctrl {b} press {self.c_press[b].value():.1f}")), y + 1, 3)
            grid.addWidget(frc, y + 2, 0)
            grid.addWidget(QtWidgets.QPushButton("Force", clicked=lambda _=0, b=b: self.move(
                f"ctrl {b} force {self.c_force[b].value():.2f}")), y + 2, 1)
            row = QtWidgets.QHBoxLayout()
            row.addWidget(QtWidgets.QPushButton("Stop", clicked=lambda _=0, b=b: self.cmd(f"ctrl {b} idle"),
                                                toolTip="Brake this motor where it is and end its control "
                                                        "(an automatic unwind too)"))
            row.addWidget(QtWidgets.QPushButton("Clear", clicked=lambda _=0, b=b: self.cmd(f"ctrl {b} clear"),
                                                toolTip="Clear the faults of this branch. If the arm still does not "
                                                        "follow the cord, the device unwinds again"))
            row.addWidget(QtWidgets.QPushButton("Rewind", clicked=lambda _=0, b=b: self.move(f"ctrl {b} rewind"),
                                                toolTip="Bring the cord and the arm back together, then clear the faults:\n"
                                                        "loose cord: wind until it is taut (check first that it is "
                                                        "still on the spool);\narm behind the cord (protection platform "
                                                        "lifted): unwind until they agree.\nStops by position, not by "
                                                        "the motor slowing down. Needs shaft + platform calibration"))
            grid.addLayout(row, y + 3, 0, 1, 4)
        y = 4 * len(BRANCHES)
        btn_all = QtWidgets.QPushButton("STOP ALL", clicked=lambda: self.cmd("ctrl all idle"))
        btn_all.setToolTip("Brakes the 3 motors where they are and ends the control. The arms are not lifted: "
                           "use Park arms for that")
        btn_all.setStyleSheet("QPushButton:enabled { font-weight: bold; color: #c00 }")
        grid.addWidget(btn_all, y, 0, 1, 2)
        grid.addWidget(QtWidgets.QPushButton("Park arms", clicked=lambda: self.cmd("ctrl park", timeout=12),
                                             toolTip="All calibrated arms to the top, then brake"), y, 2, 1, 2)
        grid.addWidget(QtWidgets.QPushButton("Waving", clicked=lambda: self.move("ctrl wave"),
                                             toolTip="The calibrated arms go down and up like a wave (sine, 120° between "
                                                     "branches, 3 mm, 4 s per cycle) until Park arms or STOP ALL"),
                       y + 1, 0, 1, 2)
        self.chk_guard = QtWidgets.QCheckBox("Guards", checked=True,
                                             toggled=lambda on: self.cmd(f"ctrl guard {'on' if on else 'off'}"))
        grid.addWidget(self.chk_guard, y + 1, 2, 1, 2)
        row = QtWidgets.QHBoxLayout()
        row.addWidget(QtWidgets.QLabel("Pressure limit"))
        self.c_pmax = QtWidgets.QDoubleSpinBox(minimum=10, maximum=3000, value=1000, singleStep=50, decimals=0,
                                               suffix=" hPa", keyboardTracking=False)
        self.c_pmax.setToolTip("Mean pressure of a branch at which its arm backs off (and shows 'too much pressure'). "
                               "Same pressure as the plots (minus the stored zero); without a zero, above the pressure "
                               "when the stream started. Set in the device until it restarts")
        self.c_pmax.valueChanged.connect(lambda v: self.cmd(f"ctrl set pmax {v:.0f}"))
        row.addWidget(self.c_pmax)
        row.addStretch(1)
        grid.addLayout(row, y + 2, 0, 1, 4)
        return g

    def _motor_box(self):
        g = QtWidgets.QGroupBox("Manual motors")     # a long title would set the panel's minimum width
        g.setToolTip("Jog auto-brakes after its time. It takes the motor from the control")
        grid = QtWidgets.QGridLayout(g)
        self.m_duty, self.m_ms = {}, {}
        for r, b in enumerate(BRANCHES):      # settings on one row, the buttons below them
            grid.addWidget(QtWidgets.QLabel(b), 2 * r, 0)
            d = QtWidgets.QSpinBox(minimum=-95, maximum=95, value=30, suffix=" %")
            ms = QtWidgets.QSpinBox(minimum=10, maximum=20000, value=200, singleStep=50, suffix=" ms")
            self.m_duty[b], self.m_ms[b] = d, ms
            grid.addWidget(d, 2 * r, 1)
            grid.addWidget(ms, 2 * r, 2)
            grid.addWidget(QtWidgets.QPushButton("Jog", clicked=lambda _=0, b=b: self._jog(b)), 2 * r + 1, 1)
            grid.addWidget(QtWidgets.QPushButton("Brake", clicked=lambda _=0, b=b: self.cmd(f"motor {b} brake")),
                           2 * r + 1, 2)
        grid.addWidget(QtWidgets.QPushButton("All coast", clicked=lambda: self.cmd("motor all coast")),
                       2 * len(BRANCHES), 0, 1, 3)
        return g

    def _diag_box(self):
        g = QtWidgets.QGroupBox("Diagnostics")
        grid = QtWidgets.QGridLayout(g)
        items = [("Scan I²C", "scan"), ("Check IDs", "id"), ("Read pressure", "press"),
                 ("Read magnetic", "mag"), ("Read IMU", "imu"), ("Battery", "bat"),
                 ("Sampling stats", "sense stats"), ("Reset stats", "sense stats reset"),
                 ("Status", "status"), ("LEDs auto", "led auto")]
        for i, (label, c) in enumerate(items):
            btn = QtWidgets.QPushButton(label, clicked=lambda _=0, c=c: self._diag(c))
            grid.addWidget(btn, i // 2, i % 2)
        # Battery calibration: enter the multimeter reading at the battery, the device scales its ADC
        row = QtWidgets.QHBoxLayout()
        self.bat_ref = QtWidgets.QDoubleSpinBox(minimum=3.0, maximum=4.4, value=4.0, singleStep=0.001,
                                                decimals=3, suffix=" V")
        self.bat_ref.setToolTip("Battery voltage measured with a multimeter right now")
        row.addWidget(QtWidgets.QLabel("VBAT (DMM)"))
        row.addWidget(self.bat_ref)
        grid.addLayout(row, (len(items) + 1) // 2, 0, 1, 2)
        grid.addWidget(QtWidgets.QPushButton("Calibrate", clicked=lambda: self.cmd(
            f"bat cal {round(self.bat_ref.value() * 1000)}", cb=lambda r: self._diag("bat"))), (len(items) + 3) // 2, 0)
        grid.addWidget(QtWidgets.QPushButton("Reset", clicked=lambda: self.cmd(
            "bat cal reset", cb=lambda r: self._diag("bat"))), (len(items) + 3) // 2, 1)
        return g

    def _pressure_tab(self):
        w = QtWidgets.QWidget()
        v = QtWidgets.QVBoxLayout(w)
        row = QtWidgets.QHBoxLayout()
        self.chk_ac = QtWidgets.QCheckBox("Pulse view: remove DC, average of the last")
        self.chk_ac.setToolTip("Each sample minus the mean of the samples before it: only the past is used, so what "
                               "is already drawn never changes. The DC value is in each plot's title")
        self.ac_win = QtWidgets.QDoubleSpinBox(minimum=0.5, maximum=20, value=5.0, singleStep=0.5,
                                               decimals=1, suffix=" s")
        self.ac_win.setToolTip("Also used for the pulse matrix. Several beats: the pulse shape is kept, "
                               "only slow drift (hold-down, breathing) is removed")
        self.ac_win.valueChanged.connect(lambda _: self._ac_reset(history=True))
        row.addWidget(self.chk_ac)
        row.addWidget(self.ac_win)
        row.addSpacing(20)
        self.chk_same_y = QtWidgets.QCheckBox("Same vertical span per branch", checked=True)
        self.chk_same_y.setToolTip("The 3 plots of a branch share the span of the one with the largest swing, each "
                                   "centred on its own signal: amplitudes compare at a glance. Off: each plot scales itself")
        self.chk_same_y.toggled.connect(self._same_y_toggled)
        row.addWidget(self.chk_same_y)
        row.addStretch(1)
        v.addLayout(row)
        gl = pg.GraphicsLayoutWidget()
        v.addWidget(gl)
        # one plot per sensor (own vertical scale): rows = branches, columns = position 1..3
        self.p_curves, self.p_plots, self.p_title_t = {}, {}, 0.0
        first = None
        for r, b in enumerate(BRANCHES):
            for i in range(3):
                ln = f"{b}{i + 1}"
                p = live_plot(gl, ylabel="hPa" if i == 0 else None, row=r, col=i, title=ln)
                p.showGrid(x=True, y=True, alpha=0.3)
                if first is None:
                    first = p
                else:
                    p.setXLink(first)
                self.p_plots[ln] = p
                self.p_curves[ln] = p.plot(pen=pg.mkPen(PEN[i], width=1))
        # Pressure zero: stored per sensor in the device (NVS) and subtracted by the firmware.
        row = QtWidgets.QHBoxLayout()
        row.addWidget(QtWidgets.QPushButton(
            "Zero pressure", clicked=self._zero_press,
            toolTip="Moves the arms to the top, then stores each sensor's reading as its zero (kept in the device)"))
        row.addWidget(QtWidgets.QPushButton(
            "Follow ambient", clicked=lambda: self.cmd("press zero common", cb=self._zero_done, timeout=8),
            toolTip="The weather changed since the zero: shift all 9 by the same amount (nothing touching, not saved)"))
        row.addWidget(QtWidgets.QPushButton(
            "Read zero", clicked=lambda: self.cmd("press zero show", cb=self._zero_reply)))
        row.addWidget(QtWidgets.QPushButton(
            "Clear zero", clicked=lambda: self.cmd("press zero clear", cb=lambda r: self.cmd(
                "press zero show", cb=self._zero_done))))
        for i in range(row.count()):
            self._needs_dev(row.itemAt(i).widget())
        v.addLayout(row)
        self.lbl_zero = QtWidgets.QLabel("")
        self.lbl_zero.setWordWrap(True)
        v.addWidget(self.lbl_zero)
        return w

    def _pulse_tab(self):
        w = QtWidgets.QWidget()
        v = QtWidgets.QVBoxLayout(w)
        lbl = QtWidgets.QLabel(
            f"One pulse per branch: the sensors that see it upright (DC removed as in the Pressure tab), combined "
            f"with the weights that fit them best over the last {PULSE_WIN_S:.0f} s. A sensor that sees the pulse "
            f"upside down (the pad tilts) is left out: it is shown as 'inverted' in the title. Artery position: "
            f"centroid of the upright pulse amplitudes, 0 = sensor 2, sensors 1 / 3 at ∓{PITCH_MM} mm; with an "
            f"inverted sensor and the strongest one at an edge, the artery is at or beyond that edge. Not shown "
            f"while the 3 sensors do not see one common pulse (coherence < {PULSE_MIN_COH}).")
        lbl.setWordWrap(True)
        v.addWidget(lbl)
        gl = pg.GraphicsLayoutWidget()
        v.addWidget(gl)
        self.u_curves, self.u_plots, self.u_title_t = {}, {}, 0.0
        first = None
        for r, br in enumerate(BRANCHES):
            p = live_plot(gl, ylabel="hPa", row=r, col=0, title=br)
            p.showGrid(x=True, y=True, alpha=0.3)
            if first is None:
                first = p
            else:
                p.setXLink(first)
            self.u_plots[br] = p
            self.u_curves[f"{br}_pulse"] = p.plot(pen=pg.mkPen(PEN[r], width=1))
        pp = live_plot(gl, ylabel="mm  (sensor 1 → sensor 3)", row=0, col=1, rowspan=3,
                       title="Artery position across each branch")
        pp.showGrid(x=True, y=False, alpha=0.3)
        pp.setXLink(first)
        pp.setYRange(-1.5 * PITCH_MM, 1.5 * PITCH_MM)
        pp.getViewBox().setMouseEnabled(y=False)
        for i, y in enumerate(POS_MM):
            pp.addItem(pg.InfiniteLine(pos=y, angle=0, label=f"sensor {i + 1}", labelOpts={"position": 0.05},
                                       pen=pg.mkPen("#888", style=QtCore.Qt.PenStyle.DashLine)))
        pp.addLegend(offset=(-10, 10))
        for r, br in enumerate(BRANCHES):
            self.u_curves[f"{br}_vpos"] = pp.plot(pen=pg.mkPen(PEN[r], width=2), name=br, connect="finite")
        gl.ci.layout.setColumnStretchFactor(0, 3)
        gl.ci.layout.setColumnStretchFactor(1, 2)
        return w

    def _matrix_tab(self):
        w = QtWidgets.QWidget()
        v = QtWidgets.QVBoxLayout(w)
        v.addWidget(QtWidgets.QLabel("Pulse amplitude (peak-to-peak of AC, last 3 s, DC removed as in the Pressure tab) and DC per sensor. "
                                     "Columns = branches along the artery, rows = position across it."))
        self.mtx = QtWidgets.QTableWidget(3, 3)
        self.mtx.setHorizontalHeaderLabels([f"Branch {b}" for b in BRANCHES])
        self.mtx.setVerticalHeaderLabels(["pos 1", "pos 2", "pos 3"])
        self.mtx.horizontalHeader().setSectionResizeMode(QtWidgets.QHeaderView.ResizeMode.Stretch)
        self.mtx.verticalHeader().setSectionResizeMode(QtWidgets.QHeaderView.ResizeMode.Stretch)
        font = self.mtx.font()
        font.setPointSize(14)
        self.mtx.setFont(font)
        for r in range(3):
            for c in range(3):
                it = QtWidgets.QTableWidgetItem("-")
                it.setTextAlignment(QtCore.Qt.AlignmentFlag.AlignCenter)
                self.mtx.setItem(r, c, it)
        v.addWidget(self.mtx)
        return w

    def _zero_press(self):
        if QtWidgets.QMessageBox.question(
                self, "Zero pressure", "The arms will move to the top, then the 9 sensors are zeroed.\n"
                "Nothing must touch them: take the device off the wrist.\n\nContinue?"
        ) != QtWidgets.QMessageBox.StandardButton.Yes:
            return
        self.cmd("ctrl park", timeout=12, cb=lambda r: self._zero_done(r) if not r.ok else self.cmd(
            "press zero", cb=self._zero_done, timeout=8))

    def _zero_done(self, r):
        """The zero changed: show it and start the plots again."""
        if not self.dev:
            return
        if not r.ok:
            QtWidgets.QMessageBox.warning(self, "Pressure zero", f"Not done:\n{r.status}")
            return
        self._zero_reply(r)
        self.health["zero"] = "zero=1" in r.status
        self._show_health()
        self._clear_plots_soon()

    def _zero_reply(self, r):
        if not r.ok or not self.dev:
            return
        z = {}
        for ln in r.lines:
            parts = ln.split()
            if len(parts) >= 2 and parts[0] in LANES:
                z[parts[0]] = float(parts[1])
        on = "zero=1" in r.status
        self.dev.zero, self.dev.zero_set = z, on            # for the header of a recording
        self.lbl_zero.setText("Zero, already subtracted (hPa):  " + "  ".join(f"{k} {v:.2f}" for k, v in z.items())
                              if on else "Not zeroed: the plots show absolute pressure (about 900-1000 hPa, different "
                              "for each sensor). Press 'Zero pressure' with nothing touching the sensors.")

    def _mag_tab(self):
        gl = pg.GraphicsLayoutWidget()
        self.m_curves = {}
        for r, b in enumerate(BRANCHES):
            p = live_plot(gl, row=r, col=0, title=f"{b} shaft field (mT)")
            p.addLegend(offset=(5, 5))
            for i, a in enumerate("xyz"):
                self.m_curves[f"{b}s_{a}"] = p.plot(pen=PEN[i], name=a)
            p = live_plot(gl, row=r, col=1, title=f"{b} shaft angle, on-chip (deg)")
            self.m_curves[f"{b}s_ang"] = p.plot(pen=PEN[0])
            p = live_plot(gl, row=r, col=2, title=f"{b} platform field (mT)")
            p.addLegend(offset=(5, 5))
            for i, a in enumerate("xyz"):
                self.m_curves[f"{b}p_{a}"] = p.plot(pen=PEN[i], name=a)
        return gl

    def _ctrl_tab(self):
        gl = pg.GraphicsLayoutWidget()
        self.k_curves = {}
        for r, b in enumerate(BRANCHES):
            p = live_plot(gl, row=r, col=0, title=f"{b}: cord wound / arm position (mm)")
            p.addLegend(offset=(5, 5))
            self.k_curves[f"{b}_xs"] = p.plot(pen=pg.mkPen(PEN[0], width=1), name="cord")
            self.k_curves[f"{b}_xp"] = p.plot(pen=pg.mkPen(PEN[1], width=1), name="arm")
            q = live_plot(gl, row=r, col=1, title=f"{b}: duty (%)")
            self.k_curves[f"{b}_duty"] = q.plot(pen=PEN[2])
            m = live_plot(gl, row=r, col=2, title=f"{b}: mean pressure (hPa)")
            self.k_curves[f"{b}_pm"] = m.plot(pen=PEN[0])
            fo = live_plot(gl, row=r, col=3, title=f"{b}: force estimate (N)")
            self.k_curves[f"{b}_f"] = fo.plot(pen=PEN[1])
        return gl

    def _imu_tab(self):
        gl = pg.GraphicsLayoutWidget()
        self.i_curves = {}
        pa = live_plot(gl, row=0, col=0, title="Accelerometer (g)")
        pg_ = live_plot(gl, row=1, col=0, title="Gyroscope (dps)")
        for p in (pa, pg_):
            p.addLegend(offset=(5, 5))
        for i, a in enumerate("xyz"):
            self.i_curves["a" + a] = pa.plot(pen=PEN[i], name="a" + a)
            self.i_curves["g" + a] = pg_.plot(pen=PEN[i], name="g" + a)
        return gl

    def _console_tab(self):
        w = QtWidgets.QWidget()
        v = QtWidgets.QVBoxLayout(w)
        self.log = QtWidgets.QPlainTextEdit(readOnly=True)
        self.log.setMaximumBlockCount(5000)
        self.log.setFont(QtGui.QFontDatabase.systemFont(QtGui.QFontDatabase.SystemFont.FixedFont))
        v.addWidget(self.log)
        self.inp = QtWidgets.QLineEdit(placeholderText="command (help)")
        self.inp.returnPressed.connect(self._console_send)
        v.addWidget(self._needs_dev(self.inp))
        return w

    # ------------------------------------------------------------------ commands
    def _log_line(self, s: str):
        self.log.appendPlainText(s)

    def cmd(self, line: str, cb=None, timeout: float = 5.0, quiet: bool = False):
        if not self.dev:
            self.statusBar().showMessage("not connected", 2000)
            return
        if not quiet:
            self._log_line(f"> {hide_password(line)}")
        dev = self.dev

        def run():
            try:
                r = dev.command(line, timeout=timeout, check=False)
            except Exception as e:      # noqa: BLE001 - shown to the user
                r = e
            self.bridge.reply.emit(cb, r, line, quiet)

        threading.Thread(target=run, daemon=True).start()

    def _on_reply(self, cb, r, line, quiet):
        line = hide_password(line)
        if isinstance(r, _AsyncLine):
            self._log_line("  # " + r.status)
            return
        if isinstance(r, Exception):
            if self.dev:
                self._log_line(f"! {line}: {r}")
            if cb:
                cb(Reply(False, str(r)))
            return
        if not self.dev and not r.ok:
            pass                                # left over from a closed connection
        elif not quiet or not (r.ok or r.status.startswith("connection lost")):
            for ln in r.lines:
                self._log_line("  " + ln)
            self._log_line(("OK " if r.ok else "ERR ") + r.status)
            if not r.ok:
                self.statusBar().showMessage(f"{line}: ERR {r.status}", 5000)
        if cb:
            cb(r)

    def _console_send(self):
        t = self.inp.text().strip()
        self.inp.clear()
        if t:
            self.cmd(t, timeout=10)

    def _diag(self, c):
        self.cmd(c, timeout=10)
        self.tabs.setCurrentWidget(self.console_w)

    # ------------------------------------------------------------------ actions
    def _refresh_ports(self, select: str | None = None):
        self.port_cb.clear()
        ports = sorted(serial.tools.list_ports.comports(), key=lambda p: (p.vid != ESPRESSIF_VID, is_scale_port(p)))
        for p in ports:
            self.port_cb.addItem(p.device + (" (force scale)" if is_scale_port(p) else
                                             " (ESP32)" if p.vid == ESPRESSIF_VID else ""), p.device)
        for url in [host_url(n) for n in known_devices()] or [DEFAULT_HOST]:
            self.port_cb.addItem(url, url)
        if select and (i := self.port_cb.findData(select)) >= 0:
            self.port_cb.setCurrentIndex(i)
        elif select and select.startswith("tcp"):
            self.port_cb.setCurrentText(select)

    def _toggle_connect(self):
        if self.dev:
            self._disconnect()
            return
        if self.connecting:
            return
        txt = self.port_cb.currentText().strip()
        idx = self.port_cb.findText(txt)
        port = self.port_cb.itemData(idx) if idx >= 0 and self.port_cb.itemData(idx) else txt.split(" ")[0]
        self._connect(port)

    def _needs_dev(self, w):
        self.dev_widgets.append(w)
        return w

    def _enable_device_ui(self, on: bool):
        for w in self.dev_widgets:
            w.setEnabled(on)
        self._cal_busy(bool(self.cal_thread and self.cal_thread.is_alive()))
        self.lbl_hint.setVisible(not on)

    def _show_battery(self, mv: int):
        self.lbl_bat.setText(f"Battery {mv / 1000:.2f} V" if mv else "Battery -")
        self.lbl_bat.setStyleSheet("color: #c00; font-weight: bold;" if 0 < mv < BAT_LOW_MV else "")

    @staticmethod
    def _show_toggle(btn, on: bool, text: str):
        """Update a toggle button without sending its command."""
        btn.blockSignals(True)
        btn.setChecked(on)
        btn.setText(text)
        btn.blockSignals(False)

    def _connect(self, port):
        """In a thread: over WiFi the name lookup and connection can take several seconds."""
        self.connecting = True
        self.btn_conn.setEnabled(False)
        self.btn_conn.setText("Connecting...")
        self.lbl_status.setText(f"connecting to {port}...")

        def run():
            try:
                r = Device(port)
            except Exception as e:      # noqa: BLE001 - shown to the user
                r = e
            self.bridge.opened.emit(r)
        threading.Thread(target=run, daemon=True).start()

    def _opened(self, dev):
        self.connecting = False
        self.btn_conn.setEnabled(True)
        if isinstance(dev, Exception):
            self.btn_conn.setText("Connect")
            self.lbl_status.setText("disconnected")
            QtWidgets.QMessageBox.warning(self, "Connect", str(dev))
            return
        self.dev = dev
        self.dev.on_lost = lambda why: self.bridge.lost.emit(dev, why)
        if dev.lost:                    # broke before the callback was set
            self.bridge.lost.emit(dev, dev.lost)
        self.dev.on_sample = lambda s: (self.pending.append(s), self.coll(s))
        self.dev.on_async = lambda ln: self.bridge.reply.emit(None, _AsyncLine(ln), "", False)
        self.btn_conn.setText("Disconnect")
        self._enable_device_ui(True)
        self.cmd("ver")
        self.health = {}
        self._show_health()
        self.read_health()
        self.cmd("sense", cb=self._show_sensors, quiet=True)
        self._poll_status()
        self.wifi.refresh()

    def _disconnect(self):
        self.cal_stop.set()
        try:
            self.dev.command("stream off", timeout=1, check=False)
        except Exception:           # noqa: BLE001
            pass
        self._drop_device()

    def _drop_device(self):
        self.dev.close()
        self._update_plots()                    # take in the last samples (needs the scale)
        self.dev = None
        self.streaming = False
        self.chk_rec.setChecked(False)          # closes the file
        self._show_toggle(self.btn_stream, False, "Start stream")
        self._show_toggle(self.btn_rail, False, "Rail ON")
        self._show_battery(0)
        self.lbl_zero.clear()
        self.health = {}
        self._show_health()
        self._enable_device_ui(False)
        self.btn_conn.setText("Connect")
        self.lbl_status.setText("disconnected")
        self.wifi.refresh()

    def _switch_to_wifi(self):
        if self.cal_thread and self.cal_thread.is_alive():
            self.statusBar().showMessage("a calibration or sweep is running", 3000)
            return
        url = host_url(self.dev.name) if self.dev and self.dev.name else DEFAULT_HOST
        if self.dev:
            self._disconnect()
        self._refresh_ports(url)
        self._connect(url)

    def renamed(self, old: str | None, new: str):
        """The WiFi window gave the connected device a new name."""
        remember_device(new, known_devices().get(old), forget=old)
        self.dev.name = new
        if self.dev.network:
            self.dev.port = host_url(new)       # for "Reconnect"
        self._refresh_ports(self.dev.port)

    def _on_lost(self, dev, why):
        """The link broke by itself. Nothing restarts automatically: the device has released
        the branches (WiFi), and the user decides when to press again."""
        if dev is not self.dev:
            return
        self.cal_stop.set()
        recording = self.rec_writer is not None
        port, network = dev.port, dev.network
        self._drop_device()
        self.lbl_status.setText(f"CONNECTION LOST ({why})")
        self._log_line(f"! connection lost: {why}")
        txt = f"The connection to {port} was lost.\n{why}\n\n"
        if network:
            txt += "The device moves its arms back to the top within about 5 s. On battery it goes to sleep " \
                   "after 30 s: flip it to wake it up.\n"
        if recording:
            txt += "The recording was stopped; the data so far is saved.\n"
        box = QtWidgets.QMessageBox(QtWidgets.QMessageBox.Icon.Warning, "Connection lost", txt, parent=self)
        again = box.addButton("Reconnect", QtWidgets.QMessageBox.ButtonRole.AcceptRole)
        box.addButton(QtWidgets.QMessageBox.StandardButton.Close)
        box.setAttribute(QtCore.Qt.WidgetAttribute.WA_DeleteOnClose)
        box.buttonClicked.connect(
            lambda b: b is again and not self.dev and not self.connecting and self._connect(port))
        box.open()

    def _toggle_rail(self, on):
        self.btn_rail.setText("Rail OFF" if on else "Rail ON")
        self.cmd(f"rail {'on' if on else 'off'}")
        if not on and self.btn_stream.isChecked():
            self.btn_stream.blockSignals(True)
            self.btn_stream.setChecked(False)
            self.btn_stream.setText("Start stream")
            self.btn_stream.blockSignals(False)
            self.streaming = False

    def _toggle_stream(self, on):
        self.btn_stream.setText("Stop stream" if on else "Start stream")
        if on:
            self._clear_plots()
            self.cmd("stream on", cb=self._stream_started)
            return
        down = self._arms_down()
        if down:
            box = QtWidgets.QMessageBox(QtWidgets.QMessageBox.Icon.Warning, "Stop stream",
                                        f"Not at the top: {down}.\n\nWithout the stream there is no control: an arm stays "
                                        "where it is, still pressing, and can't be moved until you start the stream "
                                        "again.", parent=self)
            park = box.addButton("Park arms, then stop", QtWidgets.QMessageBox.ButtonRole.AcceptRole)
            stop = box.addButton("Stop anyway", QtWidgets.QMessageBox.ButtonRole.DestructiveRole)
            box.addButton("Keep streaming", QtWidgets.QMessageBox.ButtonRole.RejectRole)
            box.setDefaultButton(park)
            box.exec()
            if not self.dev:                        # lost meanwhile
                return
            if box.clickedButton() is park:
                self.cmd("ctrl park", timeout=12, cb=self._parked_then_stop)
                return
            if box.clickedButton() is not stop:
                self._show_toggle(self.btn_stream, True, "Stop stream")
                return
        self.cmd("stream off")
        self.streaming = False

    def _parked_then_stop(self, r):
        if self.dev and r.ok:
            self.cmd("stream off")
            self.streaming = False
        elif self.dev:
            self._show_toggle(self.btn_stream, True, "Stop stream")
            QtWidgets.QMessageBox.warning(self, "Park arms", f"The arms could not be parked:\n{r.status}\n\n"
                                          "The stream is still running.")

    def _arms_down(self) -> str:
        out = []
        for b in BRANCHES:
            x = self.buf[f"{b}_xs"][-1] if self.buf[f"{b}_xs"] else np.nan
            if x > ARM_DOWN_MM:                     # False for nan (not calibrated)
                out.append(f"arm {b} ({x:.1f} mm)")
        return ", ".join(out)

    def move(self, line: str):
        """A command that moves an arm: a refusal is shown in a window, not only in the bottom bar."""
        def done(r):
            if r.ok or not self.dev:
                return
            if "stream on" in r.status:
                box = QtWidgets.QMessageBox(QtWidgets.QMessageBox.Icon.Warning, "The arm did not move",
                                            "The arms can only be moved while the stream is running: the control and its "
                                            "protections need the live sensor data.", parent=self)
                start = box.addButton("Start stream", QtWidgets.QMessageBox.ButtonRole.AcceptRole)
                box.addButton(QtWidgets.QMessageBox.StandardButton.Cancel)
                box.setInformativeText("Then press the button again.")
                box.exec()
                if box.clickedButton() is start and self.dev and not self.btn_stream.isChecked():
                    self.btn_stream.setChecked(True)
            else:
                QtWidgets.QMessageBox.warning(self, "The arm did not move", r.status.partition(" ")[2] or r.status)
        self.cmd(line, cb=done)

    # ------------------------------------------------------------------ what the device has stored
    def read_health(self):
        if not self.dev:
            return

        def put(key, fn):
            def cb(r):
                if r.ok and self.dev:
                    try:
                        fn(r)
                    except (ValueError, KeyError):
                        return                          # unexpected reply: stays unknown
                    self._show_health()
            self.cmd(key, cb=cb, quiet=True)
        h = self.health
        for b in BRANCHES:
            put(f"cal {b} show", lambda r, b=b: h.setdefault("cal", {}).__setitem__(b, r.kv()))
        put("press zero show", lambda r: (h.__setitem__("zero", "zero=1" in r.status), self._zero_reply(r)))
        put("ctrl params", lambda r: h.__setitem__("params", r.kv()))
        put("bat", lambda r: h.__setitem__("bat_gain", int(r.kv()["gain_ppm"])))
        put("wifi list", lambda r: h.__setitem__("wifi", int(r.kv()["n"])))

    def _show_health(self):
        pm = self.health.get("params", {}).get("pmax")
        if pm:
            self.c_pmax.blockSignals(True)
            self.c_pmax.setValue(float(pm))
            self.c_pmax.blockSignals(False)
        n = len(missing(self.health))
        ok = known(self.health)
        self.btn_status.setText("Device status" + ("" if not ok else f"  ⚠ {n} missing" if n else "  ✔"))
        self.btn_status.setStyleSheet("color: #e6820d; font-weight: bold;" if ok and n else "")
        self.status.update_view()

    def _stream_started(self, r):
        if not r.ok or not self.dev:
            self._show_toggle(self.btn_stream, False, "Start stream")
            if self.dev:
                QtWidgets.QMessageBox.warning(self, "Start stream", f"The stream did not start:\n{r.status}")
            return
        self.streaming = True
        self.rate = int(self.dev.scale.get("rate_hz", 200))
        self.flagged = 0
        if not self.btn_rail.isChecked():
            self.btn_rail.blockSignals(True)
            self.btn_rail.setChecked(True)
            self.btn_rail.setText("Rail OFF")
            self.btn_rail.blockSignals(False)

    def _apply_sensors(self):
        self.cmd(f"sense press {self.fs_cb.currentText()} {self.avg_cb.currentText()}")
        self.cmd(f"sense magavg {self.mavg_cb.currentIndex()}",
                 cb=lambda r: self.streaming and self.cmd("stream on", cb=self._stream_started))
        self._clear_plots_soon()

    def _show_sensors(self, r):
        """Show the settings the device is using."""
        kv = r.kv() if r.ok else {}
        for cb, key in ((self.fs_cb, "press_fs"), (self.avg_cb, "press_avg"), (self.mavg_cb, "mag_avg")):
            if cb.findText(kv.get(key, "")) >= 0:
                cb.setCurrentText(kv[key])

    def _jog(self, b):
        self.move(f"motor {b} {self.m_duty[b].value()} {self.m_ms[b].value()}")

    def _toggle_record(self, on):
        if on:
            path, _ = QtWidgets.QFileDialog.getSaveFileName(self, "Record to", "pulse.csv", "CSV (*.csv)")
            if not path:
                self.chk_rec.setChecked(False)
                return
            self.rec_file = open(path, "w", newline="")
            self.rec_writer = csv.writer(self.rec_file)
            self.rec_header = False
            self.statusBar().showMessage(f"recording to {path}" + (
                "" if self.streaming else " (starts with the stream)"), 5000)
        else:
            self.rec_writer = None
            if self.rec_file:
                self.rec_file.close()
                self.rec_file = None

    def _write_rec_header(self):
        dev = self.dev
        if not dev:
            return
        self.rec_writer.writerow(["# " + " ".join(f"{k}={v:g}" for k, v in dev.scale.items())])
        self.rec_writer.writerow([f"# pressure zero subtracted (hPa): set={int(dev.zero_set)} "
                                  + " ".join(f"{k}={v:.3f}" for k, v in dev.zero.items())])
        self.rec_writer.writerow(dev.header)

    def _ctrl_event(self, br, old, new):
        """The automatic unwind (arm not following the cord) is reported, not only shown."""
        if new[0] == M_UNWIND and old[0] != M_UNWIND:
            msg = f"{br}: arm not following the cord: unwinding until cord and arm agree"
        elif old[0] == M_UNWIND and new[0] != M_UNWIND:
            msg = (f"{br}: unwind stopped, the arm still does not follow the cord (protection platform held up, "
                   "or Stop). Free it, then Clear or Rewind to try again" if new[1] & F_BREAKAWAY else
                   f"{br}: cord and arm agree again, faults cleared")
        else:
            return
        self._log_line("# " + msg)
        self.statusBar().showMessage(msg, 10000)

    def _poll_status(self):
        if not self.dev:
            return
        # Every poll is answered, so a longer silence means the device is out of reach (TCP
        # itself takes much longer to notice). A slow command may hold the replies back.
        if self.dev.network and time.monotonic() - self.dev.last_rx > max(LOST_S, self.dev.cmd_timeout + 2):
            self._on_lost(self.dev, "the device stopped answering")
            return

        def show(r):
            if not r.ok or not self.dev:
                return
            kv = r.kv()
            self._show_battery(int(kv.get("vbat_mv", 0)))
            self.lbl_status.setText(
                f"{self.dev.name or ''}   {self.dev.port}   USB {'yes' if kv.get('usb') == '1' else 'no'}   "
                f"rail {'ON' if kv.get('rail') == '1' else 'off'}   "
                f"IMU {kv.get('imu')}   wake {kv.get('wake')}")
            rail = kv.get("rail") == "1"
            if rail != self.btn_rail.isChecked():
                self.btn_rail.blockSignals(True)
                self.btn_rail.setChecked(rail)
                self.btn_rail.setText("Rail OFF" if rail else "Rail ON")
                self.btn_rail.blockSignals(False)
        self.cmd("status", cb=show, quiet=True, timeout=2)
        self.cmd("ping", quiet=True, timeout=2)

    # ------------------------------------------------------------------ plotting
    def _same_y_toggled(self, on: bool):
        if not on:                                  # back to each plot scaling itself
            for p in self.p_plots.values():
                p.enableAutoRange(axis="y")

    def _same_y_span(self, ys: dict):
        """Per branch: every plot gets the vertical span of the trace with the largest swing,
        centred on its own trace, so the 3 amplitudes compare directly."""
        for b in BRANCHES:
            ext = {}
            for i in range(3):
                y = ys[f"{b}{i + 1}"]
                y = y[np.isfinite(y)]
                if len(y):
                    ext[f"{b}{i + 1}"] = (float(y.min()), float(y.max()))
            if not ext:
                continue
            span = max(hi - lo for lo, hi in ext.values())
            half = 0.5 * max(span, 1e-3) * 1.05     # 5 % margin; floor so a flat line still has a range
            for ln, (lo, hi) in ext.items():
                mid = 0.5 * (lo + hi)
                self.p_plots[ln].setYRange(mid - half, mid + half, padding=0)

    def _update_plots(self):
        while self.pending:
            self._ingest(self.pending.popleft())
        b = self.buf
        if not b["t"]:
            return
        t = np.fromiter(b["t"], float)
        t = t - t[-1]
        now = time.monotonic()
        if now - self.pfit_t > 0.25:                # cheap (3 SVDs of 3 x 600): runs on every tab
            self.pfit_t = now
            self._pulse_fit()
        tab = self.tabs.currentWidget()
        if tab is self.press_w:
            ac = self.chk_ac.isChecked()
            ys = {}
            for ln, c in self.p_curves.items():
                ys[ln] = np.fromiter(b[f"{ln}_ac" if ac else ln], float)
                c.setData(t, ys[ln])
            if self.chk_same_y.isChecked():
                self._same_y_span(ys)
            if now - self.p_title_t > 0.5:          # titles: the DC, also in the pulse view
                self.p_title_t = now
                for ln, p in self.p_plots.items():
                    p.setTitle(f"{ln}   DC {b[ln][-1]:.1f} hPa")
        elif tab is self.pulse_w:
            for k, c in self.u_curves.items():
                c.setData(t, np.fromiter(b[k], float))
            if now - self.u_title_t > 0.5:
                self.u_title_t = now
                for br, p in self.u_plots.items():
                    g, coh = self.pfit[br]
                    if g is None:
                        p.setTitle(f"{br}   (waiting for {PULSE_WIN_S:.0f} s of data)")
                        continue
                    ga = np.abs(g).sum()            # signed: < 0 = that sensor sees the pulse inverted
                    share = "/".join(f"{100 * x / ga:+.0f}" for x in g) if ga > 0 else "-"
                    where = artery_text(g, self.vpos[br])
                    p.setTitle(f"{br}   {where}   coherence {coh:.2f}   sensors 1/2/3: {share} %   "
                               f"pulse {np.ptp(list(b[f'{br}_pulse'])[-int(PULSE_WIN_S * self.rate):]) * 100:.0f} Pa p-p")
        elif tab is self.mtx_w:
            n3 = int(3 * self.rate)
            amps = {}
            for ln in LANES:
                ac = np.fromiter(b[f"{ln}_ac"], float)[-n3:]
                amps[ln] = (np.ptp(ac) * 100 if len(ac) else 0.0, b[ln][-1] if b[ln] else 0.0)  # Pa, hPa
            top = max(a for a, _ in amps.values()) or 1.0
            for ci, br in enumerate(BRANCHES):
                for ri in range(3):
                    a, dc = amps[f"{br}{ri + 1}"]
                    it = self.mtx.item(ri, ci)
                    it.setText(f"{a:.1f} Pa\n{dc:.1f} hPa")
                    k = a / top
                    it.setBackground(QtGui.QColor(int(255 * k), int(120 * (1 - k)), 60, 160))
        elif tab is self.mag_w:
            for k, c in self.m_curves.items():
                c.setData(t, np.fromiter(b[k], float))
        elif tab is self.ctrl_w:
            for k, c in self.k_curves.items():
                c.setData(t, np.fromiter(b[k], float))
        elif tab is self.imu_w:
            for k, c in self.i_curves.items():
                c.setData(t, np.fromiter(b[k], float))
        self.lbl_flags.setText(f"flagged frames: {self.flagged}  last flags: 0x{self.last_flags:x}")
        for br in BRANCHES:
            mode, fault = self.ctrl_state[br]
            xs = b[f"{br}_xs"][-1] if b[f"{br}_xs"] else np.nan
            xp = b[f"{br}_xp"][-1] if b[f"{br}_xp"] else np.nan
            txt = f"{br}: {MODES.get(mode, mode)}   cord {xs:.2f}   arm {xp:.2f} mm"
            if fault:
                txt += "   " + ", ".join(FAULT_TEXT[n].upper() for i, n in enumerate(FAULTS) if fault & (1 << i))
            self.c_lbl[br].setText(txt)
            self.c_lbl[br].setStyleSheet("color: #c00" if fault else "")

    # ------------------------------------------------------------------ calibration
    def _calib_tab(self):
        w = QtWidgets.QWidget()
        h = QtWidgets.QHBoxLayout(w)
        left = QtWidgets.QWidget()
        lv = QtWidgets.QVBoxLayout(left)
        row = QtWidgets.QHBoxLayout()
        row.addWidget(QtWidgets.QLabel("Branch"))
        self.cal_branch = QtWidgets.QComboBox()
        self.cal_branch.addItems(list(BRANCHES))
        row.addWidget(self.cal_branch)
        lv.addLayout(row)

        g1 = QtWidgets.QGroupBox("1. Shaft angle  (cord REMOVED)")
        f1 = QtWidgets.QFormLayout(g1)
        self.cs_duty = QtWidgets.QSpinBox(minimum=10, maximum=95, value=95, suffix=" %")
        self.cs_secs = QtWidgets.QDoubleSpinBox(minimum=4, maximum=60, value=8, suffix=" s")
        self.cs_both = QtWidgets.QCheckBox("both directions", checked=True)
        f1.addRow("Duty", self.cs_duty)
        self.cs_secs.setToolTip("The fit needs the motor at a steady speed: spin-up, braking and speed dips\n"
                                "are found in the data and not used (grey in the plots). Longer runs leave more.")
        f1.addRow("Run time per direction", self.cs_secs)
        f1.addRow(self.cs_both)
        self.btn_cs = QtWidgets.QPushButton("Run shaft calibration", clicked=self._cal_run_shaft)
        f1.addRow(self.btn_cs)
        lv.addWidget(g1)

        g2 = QtWidgets.QGroupBox("2. Platform height  (cord attached)")
        f2 = QtWidgets.QFormLayout(g2)
        f2.addRow(QtWidgets.QLabel("Start released (arm at the top), nothing under the\n"
                                   "sensor head, protection platform not lifted."))
        self.cp_duty = QtWidgets.QSpinBox(minimum=20, maximum=80, value=60, suffix=" %")
        self.cp_duty.setToolTip("Base duty; on a friction stall the run retries with +10 % (up to +20 %)")
        self.cp_sign = QtWidgets.QComboBox()
        self.cp_sign.addItems(["-", "+"])          # rev 1: - winds the cord on all three branches
        self.cp_sign.setToolTip("Motor duty sign that WINDS the cord (tension up, arm DOWN, sensor head out). "
                                "Start with the arm at the top (least tension, magnets holding it up) and the "
                                "cord just taut. If the arm goes up instead, the run stops by itself ('rise').")
        f2.addRow("Duty (limits stall force)", self.cp_duty)
        f2.addRow("Tension direction", self.cp_sign)
        self.cp_shaft_lbl = QtWidgets.QLabel("shaft calibration: none")
        self.cp_shaft_lbl.setWordWrap(True)
        f2.addRow(self.cp_shaft_lbl)
        self.btn_cp = QtWidgets.QPushButton("Run platform calibration", clicked=self._cal_run_platform)
        f2.addRow(self.btn_cp)
        lv.addWidget(g2)

        g4 = QtWidgets.QGroupBox("Force  (rubber on a scale, device fixed)")
        f4 = QtWidgets.QFormLayout(g4)
        f4.addRow(QtWidgets.QLabel("Needs shaft + platform on the device, and the force\nscale connected. Head starts above the rubber."))
        self.cf_step = QtWidgets.QDoubleSpinBox(minimum=0.05, maximum=1.0, value=0.1, singleStep=0.05, decimals=2, suffix=" mm")
        self.cf_settle = QtWidgets.QDoubleSpinBox(minimum=1.0, maximum=30, value=1.0, suffix=" s")
        self.cf_fmax = QtWidgets.QDoubleSpinBox(minimum=0.5, maximum=10, value=3.0, decimals=1, suffix=" N")
        self.cf_pmax = QtWidgets.QDoubleSpinBox(minimum=10, maximum=2000, value=600, decimals=0, suffix=" hPa")
        self.scale_panel = ScalePanel(lambda: self.dev.port if self.dev else None)
        self.scale_panel.changed.connect(self._cal_buttons)
        f4.addRow(self.scale_panel)
        f4.addRow("Step", self.cf_step)
        f4.addRow("Settle per step (rubber creep)", self.cf_settle)
        f4.addRow("Stop at force", self.cf_fmax)
        f4.addRow("Stop at pressure", self.cf_pmax)
        self.btn_cf = QtWidgets.QPushButton("Run force calibration", clicked=self._cal_run_force)
        f4.addRow(self.btn_cf)
        lv.addWidget(g4)

        stop_row = QtWidgets.QHBoxLayout()
        self.btn_cstop = QtWidgets.QPushButton("STOP", clicked=self.cal_stop.set, enabled=False)
        self.btn_cstop.setStyleSheet("font-weight: bold; color: #c00")
        stop_row.addWidget(self.btn_cstop)
        stop_row.addWidget(QtWidgets.QPushButton("Open result...", clicked=self._cal_open))
        self.cal_shown = None               # (kind, path) of the result on screen
        self.btn_cup = QtWidgets.QPushButton("Upload shown", clicked=lambda: self.cal_shown and self._cal_upload(
            *self.cal_shown), enabled=False)
        self.btn_cup.setToolTip("Store the calibration shown on the right in the device (each run also offers "
                                "this when it ends). To send an older file, open it first")
        stop_row.addWidget(self.btn_cup)
        self.cal_summary = QtWidgets.QLabel("")
        self.cal_summary.setWordWrap(True)
        self.cal_summary.setTextInteractionFlags(QtCore.Qt.TextInteractionFlag.TextSelectableByMouse)
        lv.addWidget(self.cal_summary)
        self.cal_log = QtWidgets.QPlainTextEdit(readOnly=True)
        self.cal_log.setMinimumHeight(80)
        lv.addWidget(self.cal_log, 1)
        scroll = QtWidgets.QScrollArea(widgetResizable=True)    # taller than a small screen
        scroll.setFrameShape(QtWidgets.QFrame.Shape.NoFrame)
        scroll.setHorizontalScrollBarPolicy(QtCore.Qt.ScrollBarPolicy.ScrollBarAlwaysOff)
        scroll.setWidget(left)
        scroll.setFixedWidth(380)
        col = QtWidgets.QVBoxLayout()
        col.addWidget(scroll, 1)
        col.addLayout(stop_row)             # outside the scroll area: STOP is always visible
        h.addLayout(col)

        self.cal_tabs = QtWidgets.QTabWidget()
        gs = pg.GraphicsLayoutWidget()
        self.pl_xz = gs.addPlot(row=0, col=0, title="Shaft field X-Z (mT) + fitted ellipse")
        self.pl_xz.setAspectLocked(True)
        self.pl_xyz = gs.addPlot(row=0, col=1, title="Shaft field vs time (mT)")
        self.pl_xyz.addLegend(offset=(5, 5))
        self.pl_nl = gs.addPlot(row=1, col=0, title="Non-linearity: true - raw angle (deg) vs raw angle, + LUT")
        self.pl_res = gs.addPlot(row=1, col=1, title="Residual after correction (deg) vs raw angle")
        self.cal_tabs.addTab(gs, "Shaft result")
        gp = pg.GraphicsLayoutWidget()
        self.pl_B = gp.addPlot(row=0, col=0, title="Platform field vs cord travel (mT / mm), filled = down, hollow = up")
        self.pl_B.addLegend(offset=(5, 5))
        self.pl_s = gp.addPlot(row=0, col=1, title="Height signal vs cord travel + table")
        self.cal_tabs.addTab(gp, "Platform result")
        gf = pg.GraphicsLayoutWidget()
        self.pl_fp = gf.addPlot(row=0, col=0, title="Force (N) vs pressure DC (hPa), filled = up, hollow = down")
        self.pl_fs = gf.addPlot(row=0, col=1, title="Force (N) vs cord stretch x_shaft - x_plat (mm): "
                                "breakaway threshold only (dashed = suggested brk)")
        self.cal_tabs.addTab(gf, "Force result")
        h.addWidget(self.cal_tabs, 1)
        self.cal_branch.currentTextChanged.connect(self._cal_load_shaft)
        self._cal_load_shaft(self.cal_branch.currentText())
        return w

    def _cal_load_shaft(self, b):
        self.shaft_cal, path = calrun.load_latest(b, "shaft")
        self.shaft_path = path
        self.cp_shaft_lbl.setText(
            "shaft calibration: read from the device when the run starts (no file needed)"
            + (f"; backup for older firmware: {os.path.basename(path)}" if path else ""))

    @staticmethod
    def _hbox(*ws):
        w = QtWidgets.QWidget()
        h = QtWidgets.QHBoxLayout(w)
        h.setContentsMargins(0, 0, 0, 0)
        for x in ws:
            h.addWidget(x)
        return w

    def _cal_busy(self, busy):
        self.cal_busy = busy
        self.scale_panel.lock(busy)
        self.btn_cstop.setEnabled(busy)
        self._cal_buttons()

    def _cal_buttons(self):
        on = not self.cal_busy and self.dev is not None
        for btn in (self.btn_cs, self.btn_cp, self.btn_sw):
            btn.setEnabled(on)
        self.btn_cf.setEnabled(on and self.scale_panel.ready())
        if hasattr(self, "btn_cup"):
            self.btn_cup.setEnabled(on and self.cal_shown is not None)
        self.btn_cf.setToolTip("" if self.scale_panel.ready() else "Connect the force scale first (and calibrate it)")

    def _cal_start(self, kind, fn):
        if not self.dev:
            self.statusBar().showMessage("not connected", 2000)
            return
        if not self.btn_rail.isChecked():
            self.btn_rail.setChecked(True)
        self.cal_stop.clear()
        self._cal_busy(True)
        self.cal_log.clear()
        self._clear_plots()
        runner = calrun.Runner(self.dev, self.coll, self.bridge.cal_log.emit, self.cal_stop)

        def work():
            try:
                res = fn(runner)
                path = calrun.save(res) if kind != "sweep" else res.get("csv", "")
                self.bridge.cal_done.emit(kind, res, path)
            except calrun.Aborted:
                self.bridge.cal_log.emit("aborted, motor braked")
                self.bridge.cal_done.emit(kind, None, "")
            except Exception as e:       # noqa: BLE001 - shown to the user
                self.bridge.cal_log.emit(f"ERROR: {e}")
                self.bridge.cal_done.emit(kind, None, "")
        self.cal_thread = threading.Thread(target=work, daemon=True)
        self.cal_thread.start()

    def _cal_run_shaft(self):
        r = QtWidgets.QMessageBox.question(self, "Shaft calibration",
                                           "The cord must be REMOVED: the shaft will turn several times.\nContinue?")
        if r != QtWidgets.QMessageBox.StandardButton.Yes:
            return
        b, d, t = self.cal_branch.currentText(), self.cs_duty.value(), self.cs_secs.value()
        both = self.cs_both.isChecked()
        self._cal_start("shaft", lambda run: run.run_shaft(b, d, t, both))

    def _cal_run_platform(self):
        b = self.cal_branch.currentText()
        sign = {"+": 1, "-": -1}[self.cp_sign.currentText()]
        self._cal_load_shaft(b)             # the files may have changed since the branch was chosen
        d, file_sc = self.cp_duty.value(), self.shaft_cal
        sf = os.path.basename(self.shaft_path) if getattr(self, "shaft_path", None) else None

        def fn(run):
            # The shaft calibration the device uses; a file on this PC only for firmware that
            # can't report it (no "cal <b> shaft show").
            sc = calrun.read_device_shaft(run.dev, b)
            if sc:
                run.log(f"shaft calibration of {b}: read from the device")
            elif file_sc:
                sc = file_sc
                run.log(f"the device did not report its shaft calibration (older firmware?): using {sf}")
            else:
                raise RuntimeError(f"branch {b}: the device has no shaft calibration (or its firmware is too old "
                                   "to report it, and there is no shaft file on this PC). Run the shaft "
                                   "calibration first (cord removed), or update the firmware")
            res = run.run_platform(b, d, sign, sc)
            if sc is file_sc:
                res["shaft_file"] = sf      # the platform table is only valid with this shaft cal
            return res
        self._cal_start("platform", fn)

    def _cal_run_force(self):
        b, scale = self.cal_branch.currentText(), self.scale_panel.scale
        step, settle, fmax, pmax = self.cf_step.value(), self.cf_settle.value(), self.cf_fmax.value(), self.cf_pmax.value()
        if not self.scale_panel.ready():
            return
        self._cal_start("force", lambda run: run.run_force(b, step, settle, min(1.0, settle / 2), fmax, pmax, scale.mean))

    def _cal_open(self):
        path, _ = QtWidgets.QFileDialog.getOpenFileName(self, "Open calibration", calrun.CALIB_DIR, "JSON (*.json)")
        if path:
            with open(path, encoding="utf-8") as f:
                res = json.load(f)
            self._cal_show(res.get("type", ""), res, path)

    def _cal_upload(self, kind, path):
        """Store one calibration file in the device: only the part it holds (a platform table
        goes with the shaft calibration it was made with). Other parts on the device are kept,
        except that a new shaft calibration invalidates the platform table."""
        if not self.dev or not path:
            return
        try:
            with open(path, encoding="utf-8") as f:
                res = json.load(f)
        except (OSError, ValueError) as e:
            self.cal_log.appendPlainText(f"upload: can't read {path}: {e}")
            return
        b = res.get("branch", self.cal_branch.currentText())
        shaft = plat = force = None
        files = [path]
        if kind == "shaft":
            shaft = res
        elif kind == "platform" and res.get("shaft_source") == "device":
            plat = res                      # made with the device's own shaft: send the table only
        elif kind == "platform":
            sf = res.get("shaft_file")
            sp = os.path.join(calrun.CALIB_DIR, sf) if sf else None
            if res.get("shaft_angle_source") != "calibrated" or not sp or not os.path.exists(sp):
                QtWidgets.QMessageBox.warning(
                    self, "Upload calibration", f"This platform calibration needs the shaft calibration it was made "
                    f"with ({sf or 'none'}), and it is not on this PC.\n\nRe-run the platform calibration.")
                return
            with open(sp, encoding="utf-8") as f:
                shaft = json.load(f)
            plat, files = res, [sp, path]
        elif kind == "force":
            force = res
        else:
            return
        dev = self.dev

        def work():
            try:
                if plat is not None and shaft is None:
                    why = calrun.platform_shaft_check(dev, plat)
                    if why:
                        self.bridge.cal_log.emit(f"upload refused: {why}. Re-run the platform calibration.")
                        return
                st = calrun.upload(dev, b, shaft, plat, force)
                self.bridge.cal_log.emit(f"uploaded {b}: {st}")
                self.bridge.stored.emit()
            except Exception as e:      # noqa: BLE001 - shown to the user
                self.bridge.cal_log.emit(f"upload failed: {e}")
        self.cal_log.appendPlainText("uploading " + " + ".join(os.path.basename(x) for x in files))
        threading.Thread(target=work, daemon=True).start()

    def _cal_finished(self, kind, res, path):
        self._cal_busy(False)
        if kind == "sweep":
            if res is not None:
                self._sweep_show(res)
                self.cal_log.appendPlainText(f"sweep saved {res.get('csv')}")
            else:
                last = self.cal_log.toPlainText().splitlines()[-1:] or ["stopped"]
                self.sw_summary.setText(f"<span style='color:#c00'>{last[0]}</span>")
            return
        if self.btn_stream.isChecked():            # runs leave the stream off
            self.btn_stream.blockSignals(True)
            self.btn_stream.setChecked(False)
            self.btn_stream.setText("Start stream")
            self.btn_stream.blockSignals(False)
            self.streaming = False
        if res is None:
            return
        self.cal_log.appendPlainText(f"saved {path}")
        if kind == "shaft":
            self._cal_load_shaft(self.cal_branch.currentText())
        self._cal_show(kind, res, path)
        note = {"shaft": "\n\nA new shaft calibration invalidates the platform calibration on the device: "
                         "re-run the platform calibration afterwards.",
                "platform": "\n\nThis enables the control loop, the stroke limits and parking before power-down.",
                "force": "\n\nThe run turned the old force calibration off: until you upload this one "
                         "the device has none."}[kind]
        q = QtWidgets.QMessageBox.question(
            self, "Upload calibration",
            f"The {kind} calibration of branch {res.get('branch', '?')} is saved to a file but not on the "
            f"device yet.\n\nUpload it now?{note}")
        if q == QtWidgets.QMessageBox.StandardButton.Yes and self.dev:
            self._cal_upload(kind, path)

    def _cal_show(self, kind, res, path):
        if kind in ("shaft", "platform", "force") and path:
            self.cal_shown = (kind, path)
            self._cal_buttons()
        def dec(a, n=3000):
            a = np.asarray(a)
            return a[:: max(1, len(a) // n)]
        if kind == "force":
            self._cal_show_force(res, path)
            return
        if kind == "shaft":
            self.cal_tabs.setCurrentIndex(0)
            for p in (self.pl_xz, self.pl_xyz, self.pl_nl, self.pl_res):
                p.clear()
            ex, ez = calib.ellipse_points(res["ellipse"])
            self.pl_xz.plot(ex, ez, pen=pg.mkPen("#d62728", width=2))
            lut_phi = np.degrees(res["lut_phi_rad"])
            self.pl_nl.plot(lut_phi, res["lut_corr_deg"], pen=pg.mkPen("#d62728", width=2))
            if "_x" in res:                          # fresh run: raw data available
                x, z = dec(res["_x"]), dec(res["_z"])
                used = dec(np.asarray(res["_used"], bool)) if "_used" in res else np.ones(len(x), bool)
                grey = pg.mkBrush(120, 120, 120)
                self.pl_xz.plot(x[~used], z[~used], pen=None, symbol="o", symbolSize=3, symbolBrush=grey)
                self.pl_xz.plot(x[used], z[used], pen=None, symbol="o", symbolSize=3, symbolBrush=PEN[1])
                t = dec(res["_t"])
                for i, k in enumerate("xyz"):
                    v = dec(res["_" + k])
                    self.pl_xyz.plot(t - t[0], np.where(used, v, np.nan), pen=PEN[i], name=k, connect="finite")
                    self.pl_xyz.plot(t[~used] - t[0], v[~used], pen=None, symbol="o", symbolSize=2, symbolBrush=grey,
                                     name="not steady (not used)" if i == 0 else None)
                ph = np.degrees(dec(res["_phi"]))
                self.pl_nl.plot(ph, dec(res["_err_deg"]), pen=None, symbol="o", symbolSize=2, symbolBrush=PEN[1])
                self.pl_res.plot(ph, dec(res["_resid_deg"]), pen=None, symbol="o", symbolSize=2, symbolBrush=PEN[2])
            segs = "<br>".join(f"segment {s['segment']}: {s['turns']:+.2f} turns, {s['speed_rps']:+.3f} rev/s, "
                               f"{s['backward_steps']:.1%} backward"
                               + (f", steady {s['used_s']:.1f} of {s['run_s']:.1f} s in {s['pieces']} piece(s)"
                                  if "used_s" in s else "") for s in res["segments"])
            e = res["ellipse"]
            self.cal_summary.setText(
                f"<b>Shaft {res.get('branch', '')}</b><br>ellipse center ({e['xc']:.2f}, {e['zc']:.2f}) mT, "
                f"axes {e['a']:.2f} / {e['b']:.2f} mT, rot {np.degrees(e['rot']):.1f} deg<br>{segs}<br>"
                f"non-linearity {res['nonlinearity_pp_deg']:.1f} deg p-p, residual after LUT "
                f"{res['residual_rms_deg']:.2f} deg rms ({res['residual_pp_deg']:.1f} deg p-p)<br><small>{path}</small>")
        else:
            self.cal_tabs.setCurrentIndex(1)
            self.pl_B.clear()
            self.pl_s.clear()
            self.pl_s.plot(res["table_cord_mm"], res["table_signal_mT"], pen=pg.mkPen("#d62728", width=2))
            if "_B" in res:
                mm, B, dn, sg = res["_cord_mm"], res["_B"], res["_down"], res["_s"]
                for i, k in enumerate("xyz"):
                    self.pl_B.plot(dec(mm[dn]), dec(B[dn, i]), pen=None, symbol="o", symbolSize=4,
                                   symbolBrush=PEN[i], name=f"B{k}")
                    self.pl_B.plot(dec(mm[~dn]), dec(B[~dn, i]), pen=None, symbol="o", symbolSize=4,
                                   symbolBrush=None, symbolPen=PEN[i])
                self.pl_s.plot(dec(mm), dec(sg), pen=None, symbol="o", symbolSize=2, symbolBrush=PEN[1])
            hy = res.get("hysteresis_mm")
            self.cal_summary.setText(
                f"<b>Platform {res.get('branch', '')}</b><br>travel {res['travel_mm']:.2f} mm "
                f"({res['travel_deg']:.0f} deg of shaft), tension direction {res.get('tension_sign', 0):+d}<br>"
                f"sensitivity {res['sensitivity_mT_per_mm']:.3f} mT/mm, monotonic {res['monotonic_fraction']:.0%}, "
                f"hysteresis {('%.3f mm' % hy) if hy is not None else '-'}<br>"
                f"shaft angle: {res.get('shaft_angle_source', '?')}<br><small>{path}</small>")

    def _cal_show_force(self, res, path):
        self.cal_tabs.setCurrentIndex(2)
        for pl in (self.pl_fp, self.pl_fs):
            pl.clear()
        t = res.get("from_pressure")
        if t:
            self.pl_fp.plot(t["x"], t["N"], pen=pg.mkPen("#d62728", width=2))      # the table the device uses
        for pl, xk in ((self.pl_fp, "_p"), (self.pl_fs, "_s")):
            if xk in res:
                x, f, up = np.asarray(res[xk], float), np.asarray(res["_f"], float), np.asarray(res["_up"], bool)
                used = np.asarray(res["_p"], float) > calib.P_CONTACT_HPA     # no contact: not in the fit
                grey = pg.mkPen(120, 120, 120)
                pl.plot(x[up & used], f[up & used], pen=None, symbol="o", symbolSize=7, symbolBrush=PEN[1])
                pl.plot(x[~up & used], f[~up & used], pen=None, symbol="o", symbolSize=7, symbolBrush=None,
                        symbolPen=PEN[1])
                pl.plot(x[~used], f[~used], pen=None, symbol="x", symbolSize=6, symbolPen=grey,
                        symbolBrush=None)
        if res.get("suggested_brk_mm") is not None:
            self.pl_fs.addItem(pg.InfiniteLine(res["suggested_brk_mm"], angle=90,
                                               pen=pg.mkPen("#d62728", width=1, style=QtCore.Qt.PenStyle.DashLine)))

        def desc(t, unit):
            if not t:
                return "-"
            h = t.get("hysteresis_N")
            fit = (f"F = {t['a']:.5f}·p + {t['b']:.3g}·p² ({t['model']}, through 0; {t['points_used']} points "
                   f"with contact, grey x = no contact, not used)<br>" if "a" in t else "")
            return (fit + f"rms error {t['rms_N']:.3f} N"
                    + (f" (worst {t['max_err_N']:.3f} N)" if "max_err_N" in t else "")
                    + f", slope at 0: {t['sensitivity']:.4f} N/{unit}, "
                    f"hysteresis {('%.3f N' % h) if h is not None else '-'}")
        brk = res.get("suggested_brk_mm")
        self.cal_summary.setText(
            f"<b>Force {res.get('branch', '')}</b>: {res['points']} points, up to {res['f_max_N']:.2f} N<br>"
            f"from pressure: {desc(res.get('from_pressure'), 'hPa')}<br>"
            + (f"<span style='color:#c80'>range ended early: {res['stopped_by']} (more force than its magnets "
               f"hold); the table stops at {res['f_max_N']:.2f} N</span><br>" if res.get("stopped_by") else "")
            + (f"max cord stretch {res['max_stretch_mm']:.3f} mm -> breakaway threshold &gt; {brk:.2f} mm "
               f"(ctrl set brk; dashed line)<br>" if brk is not None else "")
            + f"<small>{path}</small>")

    # ------------------------------------------------------------------ pulse sweep
    def _sweep_tab(self):
        w = QtWidgets.QWidget()
        h = QtWidgets.QHBoxLayout(w)
        left = QtWidgets.QWidget(maximumWidth=330)
        f = QtWidgets.QFormLayout(left)
        f.addRow(QtWidgets.QLabel("Holds each level on the selected branches, records the\n"
                                  "pulse and plots its amplitude per sensor (Pa).\nNeeds calibration (force mode: force calibration)."))
        self.sw_br = {b: QtWidgets.QCheckBox(b, checked=True) for b in BRANCHES}
        f.addRow("Branches", self._hbox(*self.sw_br.values()))
        self.sw_mode = QtWidgets.QComboBox()
        self.sw_mode.addItems(["force (N)", "pressure (hPa)"])
        f.addRow("Hold-down", self.sw_mode)
        self.sw_levels = QtWidgets.QLineEdit("0.5:0.5:5")
        self.sw_levels.setToolTip("first:step:last  or  a list: 0.5, 1, 2, 3")
        f.addRow("Levels", self.sw_levels)
        self.sw_info = QtWidgets.QLabel(wordWrap=True)
        f.addRow("", self.sw_info)
        self.sw_settle = QtWidgets.QDoubleSpinBox(minimum=0.5, maximum=60, value=3, suffix=" s")
        self.sw_rec = QtWidgets.QDoubleSpinBox(minimum=2, maximum=300, value=10, suffix=" s")
        f.addRow("Settle per level", self.sw_settle)
        f.addRow("Record per level", self.sw_rec)
        for sig in (self.sw_levels.textChanged, self.sw_settle.valueChanged, self.sw_rec.valueChanged):
            sig.connect(self._sweep_info)
        self.sw_mode.currentIndexChanged.connect(
            lambda i: self.sw_levels.setText("20:20:200" if i else "0.5:0.5:5"))
        self._sweep_info()
        self.btn_sw = QtWidgets.QPushButton("Run sweep", clicked=self._sweep_run)
        f.addRow(self.btn_sw)
        f.addRow(QtWidgets.QPushButton("STOP", clicked=self.cal_stop.set, styleSheet="font-weight: bold; color: #c00"))
        self.sw_summary = QtWidgets.QLabel("")
        self.sw_summary.setWordWrap(True)
        self.sw_summary.setTextInteractionFlags(QtCore.Qt.TextInteractionFlag.TextSelectableByMouse)
        f.addRow(self.sw_summary)
        h.addWidget(left)
        gl = pg.GraphicsLayoutWidget()
        self.sw_plots = {}
        for r, b in enumerate(BRANCHES):
            p = gl.addPlot(row=r, col=0, title=f"Branch {b}: pulse amplitude (Pa) vs hold-down")
            p.addLegend(offset=(5, 5))
            p.showGrid(x=True, y=True, alpha=0.3)
            self.sw_plots[b] = p
        h.addWidget(gl, 1)
        return w

    @staticmethod
    def _parse_levels(txt):
        txt = txt.strip()
        if ":" in txt:
            a, st, b = (float(x) for x in txt.split(":"))
            if st == 0 or (b - a) / st < 0 or (b - a) / st > 200:
                raise ValueError("bad step")
            n = int(round((b - a) / st)) + 1
            return [round(a + i * st, 4) for i in range(max(n, 1))]
        return [float(x) for x in txt.replace(";", ",").split(",") if x.strip()]

    def _sweep_info(self):
        try:
            lv = self._parse_levels(self.sw_levels.text())
        except ValueError:
            lv = []
        if not lv:
            self.sw_info.setText("<span style='color:#c00'>Use first:step:last, or a list: 0.5, 1, 2</span>")
            return
        unit = "hPa" if self.sw_mode.currentIndex() else "N"
        t = len(lv) * (self.sw_settle.value() + self.sw_rec.value())
        txt = ", ".join(f"{x:g}" for x in (lv if len(lv) <= 12 else lv[:4])) + ("" if len(lv) <= 12 else f" ... {lv[-1]:g}")
        self.sw_info.setText(f"{len(lv)} levels: {txt} {unit}\nTakes about {int(t // 60)} min {int(t % 60)} s")

    def _sweep_run(self):
        if not self.dev:
            self.statusBar().showMessage("not connected", 2000)
            return
        try:
            levels = self._parse_levels(self.sw_levels.text())
            if not levels:
                raise ValueError("empty")
        except ValueError:
            QtWidgets.QMessageBox.warning(self, "Sweep", "Levels: first:step:last, or a list separated by commas")
            return
        brs = [b for b, c in self.sw_br.items() if c.isChecked()]
        mode = "force" if self.sw_mode.currentIndex() == 0 else "press"
        settle, rec = self.sw_settle.value(), self.sw_rec.value()
        out = os.path.join(os.path.dirname(os.path.abspath(__file__)), "sweeps")
        os.makedirs(out, exist_ok=True)
        csv_path = os.path.join(out, f"sweep_{time.strftime('%Y%m%d_%H%M%S')}.csv")
        self.tabs.setCurrentIndex(self.tabs.indexOf(self.btn_sw.parentWidget().parentWidget()))
        self._cal_start("sweep", lambda run: run.run_sweep(brs, mode, levels, settle, rec, csv_path))

    def _sweep_show(self, res):
        unit = "N" if res["mode"] == "force" else "hPa"
        lv = np.asarray(res["levels"], float)
        for b, p in self.sw_plots.items():
            p.clear()
            if b not in res["branches"]:
                continue
            for i in (1, 2, 3):
                amp = [r[f"{b}{i}"]["amp_Pa"] for r in res["rows"]]
                p.plot(lv, amp, pen=pg.mkPen(PEN[i - 1], width=2), symbol="o", symbolBrush=PEN[i - 1], name=f"{b}{i}")
            p.setLabel("bottom", f"hold-down ({unit})")
        txt = "<br>".join(f"<b>{b}</b>: max {v['amp_Pa']:.0f} Pa on {v['sensor']} at {v['level']:g} {unit}"
                          for b, v in res["best"].items())
        hrs = [r[f"{b}{i}"]["hr_bpm"] for r in res["rows"] for b in res["branches"] for i in (1, 2, 3)
               if r[f"{b}{i}"]["hr_bpm"]]
        if hrs:
            txt += f"<br>heart rate ~{np.median(hrs):.0f} bpm"
        self.sw_summary.setText(txt + f"<br><small>{res.get('csv', '')}</small>")

    def closeEvent(self, ev):
        self.cal_stop.set()
        if self.dev:
            self._disconnect()
        self.scale_panel.shutdown()
        if self.rec_file:
            self.rec_file.close()
        super().closeEvent(ev)


def hide_password(line: str) -> str:
    """Keep WiFi passwords out of the console log."""
    return re.sub(r'(?i)^(\s*wifi\s+set\s+(?:"(?:\\.|[^"\\])*"|\S+)\s+).+$', r"\1********", line)


class _AsyncLine:
    """Async device line (#EVT / log) routed through the reply signal."""

    def __init__(self, text):
        self.ok, self.status, self.lines = True, text, []


def main():
    app = QtWidgets.QApplication(sys.argv)
    w = MainWindow()
    w.show()
    sys.exit(app.exec())


if __name__ == "__main__":
    main()
