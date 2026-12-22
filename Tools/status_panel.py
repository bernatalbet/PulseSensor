"""Device status window: what is stored in the device, what is missing, and the live control state."""
from __future__ import annotations

import html

from pyqtgraph.Qt import QtCore, QtGui, QtWidgets

BRANCHES = "ABC"
GREEN, RED, GREY = "#2e9e4f", "#d0342c", "#888888"

PARAMS = {
    "kp": "position loop gain (duty per mm)",
    "dmin": "lowest duty that overcomes friction",
    "dmax": "highest duty the control uses",
    "slew": "duty change per 5 ms",
    "deadband": "position error that is ignored (mm)",
    "slack": "cord slack that triggers a re-tension (mm)",
    "brk": "cord stretch treated as a breakaway (mm)",
    "pmax": "pressure guard: zeroed pressure (hPa)",
    "relief": "duty used to release after an overload",
    "retension": "duty used to take up slack",
    "stall_duty": "stall guard during relief: from this duty on (positioning: at dmax)",
    "stall_deg": "stall guard: less motion than this per 100 ms (deg)",
    "stall_ms": "stall guard: for this long (ms)",
    "fmax": "force guard (N)",
    "sfrac": "Press / Force: fast approach until this fraction of the change",
    "sgain": "Press / Force: fraction of each step the measured stiffness asks for",
    "settle": "Press / Force: braked this long after each move before reading (s)",
    "stol": "Press / Force: tolerance, fraction of the target",
    "sstep": "Press / Force: largest step (mm)",
    "track": "Press / Force: 1 = correct slow drifts while holding (small pulses), 0 = never move",
    "htau": "Press / Force: while holding, the value is averaged this long (s)",
    "hstep": "Press / Force: largest change one hold correction makes (fraction of the target)",
}
LIVE = [("mode", "Mode"), ("fault", "Fault"), ("xs", "Shaft position (mm)"), ("xp", "Platform position (mm)"),
        ("target", "Target (mm)"), ("p_dc", "Pressure above reference (hPa)"), ("force", "Force (N)"),
        ("duty", "Motor duty (%)")]


def missing(h: dict) -> list[str]:
    """What a fully functional device still needs, in the order it must be done."""
    cal = h.get("cal", {})
    if len(cal) < 3 or "zero" not in h:
        return []
    out = []
    for key, label in (("shaft", "shaft angle calibration"), ("platform", "arm travel calibration"),
                       ("force", "force calibration")):
        br = [b for b in BRANCHES if cal[b].get(key) != "1"]
        if br:
            out.append(f"{label}: {', '.join(br)}")
    if not h["zero"]:
        out.append("pressure zero")
    return out


def known(h: dict) -> bool:
    return len(h.get("cal", {})) == 3 and "zero" in h


class StatusPanel(QtWidgets.QDialog):
    open_calib = QtCore.Signal()

    def __init__(self, main):
        super().__init__(main)
        self.main = main
        self.polling = False
        self.setWindowTitle("Device status")
        self.resize(760, 760)
        v = QtWidgets.QVBoxLayout(self)
        self.head = QtWidgets.QLabel(wordWrap=True)
        v.addWidget(self.head)

        g = QtWidgets.QGroupBox("Stored in the device (kept without power)")
        gv = QtWidgets.QVBoxLayout(g)
        self.tbl = self._table(6, ["", "A", "B", "C", "Needed for"])
        for r, (name, use) in enumerate((
                ("1. Shaft angle", "everything that moves by position"),
                ("2. Arm travel", "Pos, Press, parking, stroke limits"),
                ("3. Force", "Force, sweep by force, force guard"),
                ("Pressure zero", "reading hPa from 0"),
                ("Battery voltage", "optional: exact battery reading"),
                ("WiFi networks", "optional: use without USB"))):
            self._set(self.tbl, r, 0, name)
            self._set(self.tbl, r, 4, use)
        for r in (3, 4, 5):
            self.tbl.setSpan(r, 1, 1, 3)
        self._fit(self.tbl)
        gv.addWidget(self.tbl)
        row = QtWidgets.QHBoxLayout()
        self.btn_cal = QtWidgets.QPushButton("Go to Calibration", clicked=lambda: self.open_calib.emit())
        self.btn_ref = QtWidgets.QPushButton("Refresh", clicked=main.read_health)
        row.addWidget(self.btn_cal)
        row.addWidget(self.btn_ref)
        row.addStretch(1)
        gv.addLayout(row)
        v.addWidget(g)

        g = QtWidgets.QGroupBox("Control, live")
        gv = QtWidgets.QVBoxLayout(g)
        self.live = self._table(len(LIVE), ["", "A", "B", "C"])
        for r, (_, name) in enumerate(LIVE):
            self._set(self.live, r, 0, name)
        self._fit(self.live)
        gv.addWidget(self.live)
        self.foot = QtWidgets.QLabel(wordWrap=True)
        gv.addWidget(self.foot)
        v.addWidget(g)

        g = QtWidgets.QGroupBox("Control parameters (built-in values; changes with 'ctrl set' last until a restart)")
        gv = QtWidgets.QVBoxLayout(g)
        self.par = self._table(0, ["Name", "Value", "Meaning"])
        self.par.horizontalHeader().setSectionResizeMode(1, QtWidgets.QHeaderView.ResizeMode.ResizeToContents)
        self.par.horizontalHeader().setSectionResizeMode(2, QtWidgets.QHeaderView.ResizeMode.Stretch)
        gv.addWidget(self.par)
        v.addWidget(g, 1)

        self.timer = QtCore.QTimer(self, timeout=self._poll)
        self.timer.start(1000)
        self.update_view()

    # ------------------------------------------------------------------ helpers
    @staticmethod
    def _table(rows, cols):
        t = QtWidgets.QTableWidget(rows, len(cols))
        t.setHorizontalHeaderLabels(cols)
        t.verticalHeader().hide()
        t.setEditTriggers(QtWidgets.QAbstractItemView.EditTrigger.NoEditTriggers)
        t.setSelectionMode(QtWidgets.QAbstractItemView.SelectionMode.NoSelection)
        t.setFocusPolicy(QtCore.Qt.FocusPolicy.NoFocus)
        hh = t.horizontalHeader()
        hh.setSectionResizeMode(QtWidgets.QHeaderView.ResizeMode.Stretch)
        hh.setSectionResizeMode(0, QtWidgets.QHeaderView.ResizeMode.ResizeToContents)
        hh.setSectionResizeMode(len(cols) - 1, QtWidgets.QHeaderView.ResizeMode.Stretch if len(cols) == 4
                                else QtWidgets.QHeaderView.ResizeMode.ResizeToContents)
        return t

    @staticmethod
    def _fit(t):
        t.resizeRowsToContents()
        t.setFixedHeight(t.horizontalHeader().sizeHint().height() + sum(t.rowHeight(r) for r in range(t.rowCount())) + 4)

    @staticmethod
    def _set(t, r, c, text, color=None):
        it = t.item(r, c)
        if it is None:
            it = QtWidgets.QTableWidgetItem()
            t.setItem(r, c, it)
        it.setText(text)
        it.setData(QtCore.Qt.ItemDataRole.ForegroundRole, QtGui.QBrush(QtGui.QColor(color)) if color else None)

    def showEvent(self, ev):
        super().showEvent(ev)
        self.main.read_health()
        self._poll()

    # ------------------------------------------------------------------ stored data
    def update_view(self):
        """New data in main.health, or the connection changed."""
        h, on = self.main.health, self.main.dev is not None
        for w in (self.btn_cal, self.btn_ref):
            w.setEnabled(on)
        if not on or not known(h):
            self.head.setText("Reading the device..." if on else "Not connected.")
            for r in range(6):
                for c in (1, 2, 3):
                    self._set(self.tbl, r, c, "")
            if not on:
                self.polling = False
                for r in range(len(LIVE)):
                    for c in (1, 2, 3):
                        self._set(self.live, r, c, "")
                self.foot.setText("")
                self.par.setRowCount(0)
            return
        todo = missing(h)
        if todo:
            self.head.setText(f"<b style='color:{RED}'>Still missing:</b><br>"
                              + "<br>".join("• " + html.escape(t) for t in todo))
        else:
            self.head.setText(f"<b style='color:{GREEN}'>✔ Fully calibrated: everything works.</b>")
        for c, b in enumerate(BRANCHES, 1):
            k = h["cal"][b]
            extra = {"platform": f"{k.get('travel_mm', '?')} mm"}
            for r, key in enumerate(("shaft", "platform", "force")):
                ok = k.get(key) == "1"
                txt = ("✔ " + extra.get(key, "done")) if ok else "✖ missing"
                self._set(self.tbl, r, c, txt, GREEN if ok else RED)
        self._set(self.tbl, 3, 1, "✔ done" if h["zero"] else "✖ missing", GREEN if h["zero"] else RED)
        g = h.get("bat_gain")
        self._set(self.tbl, 4, 1, "?" if g is None else "factory value" if g == 1000000
                  else f"✔ calibrated ({(g - 1000000) / 10000:+.2f} %)", GREEN if g not in (None, 1000000) else GREY)
        n = h.get("wifi")
        self._set(self.tbl, 5, 1, "?" if n is None else f"✔ {n} saved" if n else "none", GREEN if n else GREY)
        par = h.get("params", {})
        self.par.setRowCount(len(par))
        for r, (k, val) in enumerate(par.items()):
            self._set(self.par, r, 0, k)
            self._set(self.par, r, 1, val)
            self._set(self.par, r, 2, PARAMS.get(k, ""))

    # ------------------------------------------------------------------ live data
    def _poll(self):
        if self.isVisible() and self.main.dev and not self.polling:
            self.polling = True
            self.main.cmd("ctrl", cb=self._show_live, quiet=True, timeout=2)

    def _show_live(self, r):
        self.polling = False
        if not r.ok or not self.main.dev:
            return
        for ln in r.lines:
            b = ln[:1]
            if b not in BRANCHES or ln[1:2] != " ":
                continue
            kv = dict(t.split("=", 1) for t in ln.split()[1:] if "=" in t)
            for row, (key, _) in enumerate(LIVE):
                val = kv.get(key, "")
                if val.startswith("~"):             # the device has no valid estimate
                    val = "-"
                bad = key == "fault" and val != "-"
                self._set(self.live, row, BRANCHES.index(b) + 1, "none" if key == "fault" and not bad else val,
                          RED if bad else None)
        kv = r.kv()
        guard = "on" if kv.get("guard") == "1" else "OFF: no protection"
        self.foot.setText(f"Guards {guard}.   " + (
            "Stream running." if kv.get("sensing") == "1"
            else "Stream stopped: these are the last known values and the arms can't be moved."))
