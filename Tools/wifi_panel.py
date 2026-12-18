"""WiFi window of the control panel: scan, choose a network, password, status, saved networks.

The scan runs on the device (it only sees 2.4 GHz networks), normally over USB.
"""
from __future__ import annotations

from pyqtgraph.Qt import QtCore, QtGui, QtWidgets

from pulsesensor.link import parse_kv, quote, remember_device

ERRORS = {
    "password": "wrong password?",
    "not_found": "network not found (2.4 GHz only)",
    "security": "security type not supported",
    "no_ip": "joined, but the router gave no IP address",
    "refused": "the network refused the connection",
}
CONNECT_WAIT_S = 60


class WifiPanel(QtWidgets.QDialog):
    use_wifi = QtCore.Signal()          # the user wants to switch the GUI to WiFi

    def __init__(self, main):
        super().__init__(main)
        self.main = main
        self.setWindowTitle("WiFi")
        self.resize(560, 560)
        self.trying: str | None = None  # network we asked the device to join
        self.try_left = 0
        self.polling = False
        self.saved: list[str] = []
        self.max_saved = 4

        v = QtWidgets.QVBoxLayout(self)
        self.lbl = QtWidgets.QLabel(wordWrap=True, textFormat=QtCore.Qt.TextFormat.PlainText)
        v.addWidget(self.lbl)
        self.btn_use = QtWidgets.QPushButton("Switch this program to WiFi", clicked=lambda: self.use_wifi.emit())
        v.addWidget(self.btn_use)

        row = QtWidgets.QHBoxLayout()
        row.addWidget(QtWidgets.QLabel("Device name"))
        self.name = QtWidgets.QLineEdit(maxLength=24)
        self.name.setValidator(QtGui.QRegularExpressionValidator(
            QtCore.QRegularExpression("[A-Za-z0-9]([A-Za-z0-9-]*[A-Za-z0-9])?")))
        self.name.setToolTip("Letters, digits and '-'. Give each device its own name: it is reached at <name>.local")
        self.name.returnPressed.connect(self.rename)
        row.addWidget(self.name, 1)
        row.addWidget(QtWidgets.QLabel(".local"))
        self.btn_name = QtWidgets.QPushButton("Rename", clicked=self.rename)
        row.addWidget(self.btn_name)
        v.addLayout(row)

        g = QtWidgets.QGroupBox("Networks")
        gv = QtWidgets.QVBoxLayout(g)
        self.tbl = QtWidgets.QTableWidget(0, 4)
        self.tbl.setHorizontalHeaderLabels(["Name", "Signal", "Security", "Saved"])
        self.tbl.verticalHeader().hide()
        self.tbl.horizontalHeader().setSectionResizeMode(0, QtWidgets.QHeaderView.ResizeMode.Stretch)
        self.tbl.setSelectionBehavior(QtWidgets.QAbstractItemView.SelectionBehavior.SelectRows)
        self.tbl.setSelectionMode(QtWidgets.QAbstractItemView.SelectionMode.SingleSelection)
        self.tbl.setEditTriggers(QtWidgets.QAbstractItemView.EditTrigger.NoEditTriggers)
        self.tbl.itemSelectionChanged.connect(self._picked)
        gv.addWidget(self.tbl)
        self.btn_scan = QtWidgets.QPushButton("Scan", clicked=self.scan)
        gv.addWidget(self.btn_scan)
        f = QtWidgets.QFormLayout()
        self.ssid = QtWidgets.QLineEdit(placeholderText="choose above, or type a hidden network")
        self.pw = QtWidgets.QLineEdit(echoMode=QtWidgets.QLineEdit.EchoMode.Password)
        self.pw.setPlaceholderText("empty for an open network")
        self.pw.returnPressed.connect(self.join)
        show = QtWidgets.QCheckBox("show")
        show.toggled.connect(lambda on: self.pw.setEchoMode(
            QtWidgets.QLineEdit.EchoMode.Normal if on else QtWidgets.QLineEdit.EchoMode.Password))
        row = QtWidgets.QHBoxLayout()
        row.addWidget(self.pw)
        row.addWidget(show)
        f.addRow("Name", self.ssid)
        f.addRow("Password", row)
        gv.addLayout(f)
        self.btn_join = QtWidgets.QPushButton("Save and connect", clicked=self.join)
        gv.addWidget(self.btn_join)
        v.addWidget(g, 1)

        g = QtWidgets.QGroupBox("Saved in the device (it joins the strongest one)")
        h = QtWidgets.QHBoxLayout(g)
        self.lst = QtWidgets.QListWidget()
        self.lst.setMaximumHeight(90)
        h.addWidget(self.lst)
        self.btn_forget = QtWidgets.QPushButton("Remove", clicked=self.forget)
        h.addWidget(self.btn_forget)
        v.addWidget(g)

        self.timer = QtCore.QTimer(self, timeout=self._poll)
        self.timer.start(1000)

    def showEvent(self, ev):
        super().showEvent(ev)
        self.refresh()

    # ------------------------------------------------------------------ device
    def refresh(self):
        """Called when shown and when the connection of the main window changes."""
        on = self.main.dev is not None
        for w in (self.btn_scan, self.btn_join, self.btn_forget):
            w.setEnabled(on)
        named = on and self.main.dev.name is not None       # None: older firmware
        self.name.setEnabled(named)
        self.btn_name.setEnabled(named)
        self.name.setText(self.main.dev.name if named else "")
        self.btn_use.setEnabled(False)
        self.trying = None
        self.polling = False
        self.btn_scan.setText("Scan")
        self.btn_join.setText("Save and connect")
        if not on:
            self.lbl.setText("Not connected. Connect the device over USB to set up its WiFi.")
            return
        self.lbl.setText("...")
        self._list()
        self._poll()

    def _poll(self):
        if self.isVisible() and self.main.dev and not self.polling:
            self.polling = True             # one at a time: a scan holds the replies back
            self.main.cmd("wifi", cb=self._status, quiet=True, timeout=2)

    def _status(self, r):
        self.polling = False
        if not self.main.dev:
            return
        if not r.ok:
            if r.status.startswith("cmd"):
                self.lbl.setText("This firmware has no WiFi support: update it.")
            return
        kv = r.kv()
        up = kv.get("connected") == "1"
        ssid, state = kv.get("ssid", "-"), kv.get("state", "?")
        err = kv.get("err", "-")
        if up:
            txt = f"Connected to {ssid}   IP {kv.get('ip')}   signal {kv.get('rssi')} dBm"
            remember_device(self.main.dev.name, kv.get("ip"))
        elif state == "off":
            txt = "WiFi is off: no saved networks."
        elif state == "waiting":
            txt = "Not connected, trying again in a few seconds."
        else:
            txt = "Looking for saved networks..." if state == "scanning" else f"Connecting to {ssid}..."
        if err != "-":
            txt += f"\n{kv.get('err_ssid')}: {ERRORS.get(err, err)}"
        self.lbl.setText(txt)
        self.btn_use.setEnabled(up and not self.main.dev.network)
        if self.trying is not None:
            self.try_left -= 1
            done = (up and ssid == self.trying) or (err != "-" and kv.get("err_ssid") == self.trying)
            if done or self.try_left <= 0:
                self.trying = None
                self.btn_join.setText("Save and connect")
                self.btn_join.setEnabled(True)
                if up:
                    self.pw.clear()

    def rename(self):
        new = self.name.text().lower()
        if not self.main.dev or new == self.main.dev.name:
            return
        if not self.name.hasAcceptableInput():
            QtWidgets.QMessageBox.warning(self, "WiFi", "Use letters, digits and '-' (not at the ends).")
            return
        old = self.main.dev.name

        def done(r):
            if not r.ok:
                self.lbl.setText(f"Error: {r.status}")
            elif self.main.dev:
                self.name.setText(new)
                self.main.renamed(old, new)
        self.main.cmd(f"name {new}", cb=done)

    def scan(self):
        self.btn_scan.setEnabled(False)
        self.btn_scan.setText("Scanning...")
        self.main.cmd("wifi scan", cb=self._scanned, timeout=45)

    def _scanned(self, r):
        self.btn_scan.setEnabled(self.main.dev is not None)
        self.btn_scan.setText("Scan")
        if not r.ok:
            self.lbl.setText(f"Scan failed: {r.status}")
            return
        nets = [parse_kv(ln[4:]) for ln in r.lines if ln.startswith("net ")]
        self.tbl.setRowCount(len(nets))
        for i, n in enumerate(nets):
            auth = n.get("auth", "?")
            usable = auth in ("open", "wpa2", "wpa3")
            cells = [n.get("ssid", ""), f"{n.get('rssi')} dBm", auth if usable else f"{auth} (not supported)",
                     "yes" if n.get("saved") == "1" else ""]
            for c, t in enumerate(cells):
                it = QtWidgets.QTableWidgetItem(t)
                if not usable:
                    it.setFlags(QtCore.Qt.ItemFlag.NoItemFlags)
                self.tbl.setItem(i, c, it)
        self.tbl.resizeColumnsToContents()      # the name column keeps stretching

    def _picked(self):
        rows = self.tbl.selectionModel().selectedRows()
        if rows:
            self.ssid.setText(self.tbl.item(rows[0].row(), 0).text())
            self.pw.clear()
            self.pw.setFocus()

    def join(self):
        ssid, pw = self.ssid.text(), self.pw.text()
        if not self.main.dev or self.trying is not None:
            return
        n = len(ssid.encode())
        bad = None
        if not 1 <= n <= 32:
            bad = "The network name must have 1 to 32 characters."
        elif pw and not 8 <= len(pw.encode()) <= 64:
            bad = "The password must have at least 8 characters (or be empty for an open network)."
        elif ssid not in self.saved and len(self.saved) >= self.max_saved:
            bad = f"The device already has {self.max_saved} networks: remove one first."
        if not bad:
            try:
                line = f"wifi set {quote(ssid)} {quote(pw)}"
            except ValueError as e:
                bad = str(e)
        if bad:
            QtWidgets.QMessageBox.warning(self, "WiFi", bad)
            return
        if not self._ok_to_drop():
            return
        self.btn_join.setEnabled(False)
        self.btn_join.setText("Connecting...")

        def sent(r):
            if r.ok:
                self.trying, self.try_left = ssid, CONNECT_WAIT_S
                self._list()
            else:
                self.btn_join.setEnabled(True)
                self.btn_join.setText("Save and connect")
                self.lbl.setText(f"Error: {r.status}")
        self.main.cmd(line, cb=sent)

    def _ok_to_drop(self) -> bool:
        if not self.main.dev.network:
            return True
        return QtWidgets.QMessageBox.question(
            self, "WiFi", "This program is connected over WiFi: changing the network will cut the connection.\n"
            "Continue?") == QtWidgets.QMessageBox.StandardButton.Yes

    def _list(self):
        def show(r):
            if not r.ok:
                return
            self.saved = [parse_kv(ln[6:]).get("ssid", "") for ln in r.lines if ln.startswith("saved ")]
            self.max_saved = int(r.kv().get("max", 4))
            self.lst.clear()
            self.lst.addItems(self.saved)
        self.main.cmd("wifi list", cb=show, quiet=True)

    def forget(self):
        it = self.lst.currentItem()
        if it and self.main.dev and self._ok_to_drop():
            self.main.cmd(f"wifi forget {quote(it.text())}", cb=lambda r: self._list())
