"""Force scale controls of the Calibration tab: connect, live reading, zero, known weight."""
from __future__ import annotations

import threading

import serial.tools.list_ports
from pyqtgraph.Qt import QtCore, QtWidgets

from pulsesensor.link import ESPRESSIF_VID
from pulsesensor.scale import G, ForceScale


def settings() -> QtCore.QSettings:
    return QtCore.QSettings("PulseSensor", "ps_gui")


def is_scale_port(p) -> bool:
    """The scale and the PulseSensor look the same on USB: recognise the scale used last time."""
    return bool(p.serial_number) and p.serial_number == settings().value("scale_usb_serial")


class ScalePanel(QtWidgets.QWidget):
    changed = QtCore.Signal()               # ready / not ready
    _done = QtCore.Signal(object, object)   # callback, result (worker -> GUI thread)

    def __init__(self, used_port):
        """used_port() -> port of the PulseSensor connection, which is not offered here."""
        super().__init__()
        self.used_port = used_port
        self.scale: ForceScale | None = None
        self.busy = False                   # connecting, zeroing or calibrating
        self.locked = False                 # a calibration run is using the scale
        self.was_ready = False
        self._done.connect(lambda cb, r: cb(r))

        f = QtWidgets.QFormLayout(self)
        f.setContentsMargins(0, 0, 0, 0)
        row = QtWidgets.QHBoxLayout()
        self.port = QtWidgets.QComboBox()
        self.port.setToolTip("USB port of the force scale (its own ESP32-S3, not the PulseSensor)")
        row.addWidget(self.port, 1)
        self.btn_ports = QtWidgets.QPushButton("↻", clicked=self.refresh_ports, maximumWidth=30)
        row.addWidget(self.btn_ports)
        self.btn_conn = QtWidgets.QPushButton("Connect", clicked=self._toggle)
        row.addWidget(self.btn_conn)
        f.addRow("Scale", row)

        row = QtWidgets.QHBoxLayout()
        self.lbl = QtWidgets.QLabel(wordWrap=True, minimumHeight=36)
        row.addWidget(self.lbl, 1)
        self.btn_zero = QtWidgets.QPushButton("Zero", clicked=self._zero)
        self.btn_zero.setToolTip("Nothing on the scale: store this reading as zero (kept in the scale).\n"
                                 "Repeat it whenever the scale is moved or tilted.")
        row.addWidget(self.btn_zero)
        f.addRow("Reading", row)

        row = QtWidgets.QHBoxLayout()
        self.grams = QtWidgets.QDoubleSpinBox(minimum=10, maximum=20000, value=1000, decimals=1, suffix=" g")
        self.grams.setToolTip("Real weight of the object on the scale, measured with a calibrated scale.\n"
                              "The heavier (within range), the more accurate: 1 kg or more is good.")
        row.addWidget(self.grams, 1)
        self.btn_cal = QtWidgets.QPushButton("Calibrate to", clicked=self._calibrate)
        self.btn_cal.setToolTip("Scale HORIZONTAL: press Zero with nothing on it, put the known weight on,\n"
                                "type its weight and press here. Kept in the scale.")
        row.addWidget(self.btn_cal)
        f.addRow("Known weight", row)

        self.timer = QtCore.QTimer(self, timeout=self._show)
        self.timer.start(200)
        self.refresh_ports()
        self._show()

    # ------------------------------------------------------------------ state
    def ready(self) -> bool:
        return self.scale is not None and not self.busy and self.scale.state() == "ok"

    def lock(self, on: bool):
        """A run is measuring: zeroing or disconnecting now would spoil it."""
        self.locked = on
        self._show()

    def _show(self):
        if self.scale and self.scale.lost:
            why = self.scale.lost
            self._drop()
            QtWidgets.QMessageBox(QtWidgets.QMessageBox.Icon.Warning, "Force scale",
                                  f"The connection to the scale was lost.\n{why}", parent=self).open()
        s, free = self.scale, not self.busy and not self.locked
        st = s.state() if s else "not connected"
        if st == "ok":
            v = [x[1] for x in s.recent(0.5)] or [s.vals[-1][1]]
            n = sum(v) / len(v)
            n += 0.0 if abs(n) >= 0.0005 else -n            # no "-0.000"
            self.lbl.setText(f"<b style='font-size: 14pt'>{n:.3f} N</b> &nbsp; {n / G * 1000:.1f} g")
        else:
            self.lbl.setText(st)
        self.lbl.setStyleSheet("" if st == "ok" or not s else "color: #e6820d; font-weight: bold;")
        self.port.setEnabled(free and not s)
        self.btn_ports.setEnabled(free and not s)
        self.btn_conn.setEnabled(free)
        for w in (self.btn_zero, self.btn_cal, self.grams):
            w.setEnabled(free and s is not None)
        if self.ready() != self.was_ready:
            self.was_ready = not self.was_ready
            self.changed.emit()

    def _work(self, fn, cb):
        """fn() in a thread, then cb(result or exception) in the GUI thread."""
        self.busy = True
        self._show()

        def run():
            try:
                r = fn()
            except Exception as e:      # noqa: BLE001 - shown to the user
                r = e
            self._done.emit(finish, r)

        def finish(r):
            self.busy = False
            cb(r)
            self._show()
        threading.Thread(target=run, daemon=True).start()

    # ------------------------------------------------------------------ connection
    def refresh_ports(self):
        ports = [p for p in serial.tools.list_ports.comports()
                 if p.vid == ESPRESSIF_VID and p.device != self.used_port()]
        self.port.clear()
        for p in sorted(ports, key=lambda p: not is_scale_port(p)):
            self.port.addItem(p.device + (" (scale)" if is_scale_port(p) else ""), p.device)

    def _toggle(self):
        if self.scale:
            self._drop()
            self._show()
            return
        port = self.port.currentData()
        if not port or port == self.used_port():
            self.refresh_ports()
            port = self.port.currentData()
        if not port:
            QtWidgets.QMessageBox.warning(self, "Force scale", "No other ESP32-S3 found. Is the scale plugged in?")
            return
        self.connect_to(port)

    def connect_to(self, port: str):
        self.btn_conn.setText("Connecting...")
        self._work(lambda: ForceScale(port), self._opened)

    def _opened(self, r):
        if isinstance(r, Exception):
            self.btn_conn.setText("Connect")
            QtWidgets.QMessageBox.warning(self, "Force scale", str(r))
            return
        self.scale = r
        self.btn_conn.setText("Disconnect")
        for p in serial.tools.list_ports.comports():
            if p.device == r.port and p.serial_number:
                settings().setValue("scale_usb_serial", p.serial_number)

    def _drop(self):
        if self.scale:
            self.scale.close()
            self.scale = None
        self.btn_conn.setText("Connect")

    def shutdown(self):
        self.timer.stop()
        self._drop()

    # ------------------------------------------------------------------ zero, known weight
    def _stored(self, what: str, r):
        if isinstance(r, Exception) or not r.ok:
            txt = str(r) if isinstance(r, Exception) else r.status.partition(" ")[2] or r.status
            QtWidgets.QMessageBox.warning(self, "Force scale", f"{what} not done:\n{txt}")
        elif self.scale:
            self.scale.vals.clear()         # they still have the old zero / calibration

    def _zero(self):
        self._work(self.scale.set_zero, lambda r: self._stored("Zero", r))

    def _calibrate(self):
        g = self.grams.value()
        if QtWidgets.QMessageBox.question(
                self, "Calibrate the scale",
                f"- The scale is horizontal.\n- It was zeroed in this position, with nothing on it.\n"
                f"- An object of {g:g} g is on it now.\n\nReplace the calibration stored in the scale?"
        ) == QtWidgets.QMessageBox.StandardButton.Yes and self.scale:
            self._work(lambda: self.scale.calibrate(g), lambda r: self._stored("Calibration", r))
