"""GUI connection handling, pop-ups, WiFi and status windows, off screen, against a fake device."""
import os
import sys
import time

os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")
sys.path.insert(0, os.path.dirname(__file__))
sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))
from test_link import FakeDevice  # noqa: E402  (also redirects the state file)

import ps_gui  # noqa: E402
from pyqtgraph.Qt import QtCore, QtWidgets  # noqa: E402

OFF = "OK state=off connected=0 ssid=- ip=0.0.0.0 rssi=0 client=0 port=3333 mdns=x saved=0 err=- err_ssid=-\n"
BAD = "OK state=waiting connected=0 ssid=My%20Home ip=0.0.0.0 rssi=0 client=0 saved=1 err=password err_ssid=My%20Home\n"
UP = "OK state=connected connected=1 ssid=My%20Home ip=127.0.0.1 rssi=-50 client=0 saved=1 err=- err_ssid=-\n"
SCAN = "net ssid=My%20Home rssi=-50 ch=6 auth=wpa2 saved=0\nnet ssid=Campus rssi=-60 ch=1 auth=enterprise saved=0\nOK n=2\n"

app = QtWidgets.QApplication.instance() or QtWidgets.QApplication([])


def wait(cond, s=8.0):
    end = time.monotonic() + s
    while not cond():
        assert time.monotonic() < end, "timeout"
        app.processEvents()
        time.sleep(0.01)


def test_wifi_window_and_lost_link():
    state = {"wifi": OFF}
    f = FakeDevice(name="PulseSensor 0.1.0 name=pulsesensor", replies={"wifi": lambda: state["wifi"], "wifi scan": SCAN, "wifi list": "OK n=0 max=4\n",
                            "status": "OK usb=0 rail=0 vbat_mv=4000 imu=0x70 wake=usb\n"})
    w = ps_gui.MainWindow()
    w.show()
    w._connect(f.url())
    wait(lambda: w.dev)
    p = w.wifi
    p.show()
    wait(lambda: "off" in p.lbl.text())
    assert p.name.text() == "pulsesensor"
    p.name.setText("Left-Arm")
    p.rename()
    wait(lambda: w.dev.name == "left-arm")
    assert "name left-arm" in f.lines and w.port_cb.findData("tcp://left-arm.local:3333") >= 0
    f.name = "PulseSensor 0.1.0 name=left-arm"
    w.dev.port = f.url()                # no mDNS in the test
    p.scan()
    wait(lambda: p.tbl.rowCount() == 2)
    p.tbl.selectRow(0)
    assert p.ssid.text() == "My Home"
    p.pw.setText('pass "word"')
    p._ok_to_drop = lambda: True
    p.join()
    wait(lambda: p.trying == "My Home")
    assert 'wifi set "My Home" "pass \\"word\\""' in f.lines
    assert "word" not in w.log.toPlainText() and "********" in w.log.toPlainText()
    state["wifi"] = BAD
    wait(lambda: p.trying is None)
    assert "wrong password" in p.lbl.text() and p.btn_join.isEnabled()
    state["wifi"] = UP
    wait(lambda: "Connected to My Home" in p.lbl.text())

    f.mute = True                       # reachable, but dead
    wait(lambda: w.dev is None, 15)
    assert "CONNECTION LOST" in w.lbl_status.text()
    box = next(b for b in w.findChildren(QtWidgets.QMessageBox) if b.isVisible())
    f.mute = False
    next(b for b in box.buttons() if b.text() == "Reconnect").click()
    wait(lambda: w.dev)
    assert not [ln for ln in f.lines if ln.startswith(("ctrl", "stream on", "motor")) and ln != "ctrl params"]
    w.close()
    f.close()


HDR = ("#HDR seq,t_us," + ",".join(f"p{b}{i}" for b in "ABC" for i in (1, 2, 3)) + ",ax,ay,az,gx,gy,gz,"
       + ",".join(f"{b}{r}_{a}" for b in "ABC" for r in "sp" for a in "xyza") + ",flags\n"
       "#SCALE rate_hz=200 p_lsb_per_hpa=2048\n#ZERO set=0 A1=0\n")
ROWS = "".join(f"$D,{n},{n * 5000}," + ",".join(["7"] * 39) + ",0\n" for n in range(1, 51))


def test_disabled_without_device_and_csv_header():
    f = FakeDevice(replies={"stream on": HDR + "OK stream=1\n" + ROWS, "status": "OK rail=1 vbat_mv=4000\n",
                            "press zero show": "A1 0.000 hPa\nOK zero=0\n"})
    w = ps_gui.MainWindow()
    w.show()
    gated = [w.btn_stream, w.btn_rail, w.chk_rec, w.inp, w.btn_cs, w.btn_sw, w.c_pos["A"]]
    assert not any(x.isEnabled() for x in gated) and w.lbl_hint.isVisible() and w.btn_conn.isEnabled()
    w._connect(f.url())
    wait(lambda: w.dev)
    assert all(x.isEnabled() for x in gated) and not w.lbl_hint.isVisible()
    path = os.path.join(os.path.dirname(ps_gui.Device.__init__.__globals__["STATE_FILE"]), "r.csv")
    QtWidgets.QFileDialog.getSaveFileName = staticmethod(lambda *a, **k: (path, ""))
    w.chk_rec.setChecked(True)          # before the stream: the columns are not known yet
    w.btn_stream.setChecked(True)
    wait(lambda: len(w.buf["t"]) == 50)
    wait(lambda: w.lbl_bat.text() == "Battery 4.00 V" and "Not zeroed" in w.lbl_zero.text())
    w.win_sb.setValue(20)
    assert len(w.buf["t"]) == 50        # changing the time span keeps the data
    w._disconnect()
    assert not any(x.isEnabled() for x in gated) and w.rec_file is None and not w.btn_stream.isChecked()
    with open(path, encoding="utf-8") as fh:
        text = fh.read().splitlines()
    assert "rate_hz=200" in text[0] and text[2].startswith("seq,t_us,pA1") and len(text) == 53
    for _ in range(20):
        app.processEvents()
        time.sleep(0.01)
    assert "ERR" not in w.log.toPlainText() and "!" not in w.log.toPlainText(), w.log.toPlainText()
    w.close()
    f.close()


def answer(button, seen):
    """Press a button of the next message box (they block in exec)."""
    def go():
        box = app.activeModalWidget()
        if not isinstance(box, QtWidgets.QMessageBox):
            QtCore.QTimer.singleShot(50, go)
            return
        seen.append(box.text())
        next(b for b in box.buttons() if b.text().replace("&", "") == button).click()
    QtCore.QTimer.singleShot(50, go)


CAL = "OK shaft=1 platform=1 travel_mm=5.090 force={} src=pressure\n"
CTRL = ("".join(f"{b} mode=idle fault={'stall' if b == 'B' else '-'} cal=110 xs=0.990 xp=0.905 target=1.000 p_dc=1.25 "
                "force=~0.00 duty=0\n" for b in "ABC") + "OK guard=1 wdt_ms=0 sensing=0\n")


def test_status_window_and_popups():
    hdr = HDR.replace(",flags", "," + ",".join(f"{b}_{k}" for b in "ABC" for k in ("xs", "xp", "f", "duty", "mode", "fault"))
                      + ",flags")
    down = "".join(f"$D,{n},{n * 5000}," + ",".join(["7"] * 39) + ",100,100,-32768,0,1,0" + ",5,5,-32768,0,0,0" * 2 + ",0\n"
                   for n in range(20))                                         # n = 0: t_us 0, must be ignored
    rep = {"status": "OK rail=1 vbat_mv=4000\n", "stream on": hdr + "OK stream=1\n" + down, "ctrl": CTRL,
           "press zero show": "A1 900.000 hPa\nOK zero=1\n", "ctrl params": "OK kp=0.6 brk=1\n",
           "bat": "OK vbat_mv=4000 gain_ppm=1000000\n", "wifi list": "OK n=1 max=4\n",
           "sense": "OK rate_hz=200 press_fs=4060 press_avg=16 mag_avg=4x\n",
           "ctrl A pos 1.000": "ERR state sampling must be running (stream on)\n",
           "ctrl B force 1.00": "ERR ctrl no force calibration (or force estimate unavailable)\n"}
    rep.update({f"cal {b} show": CAL.format(0) for b in "ABC"})
    f = FakeDevice(replies=rep)
    w = ps_gui.MainWindow()
    w.show()
    w._connect(f.url())
    wait(lambda: "1 missing" in w.btn_status.text() and w.avg_cb.currentText() == "16")
    w.btn_status.click()
    p = w.status
    wait(lambda: "force calibration: A, B, C" in p.head.text() and p.live.item(1, 2).text() == "stall")
    assert "5.09" in p.tbl.item(1, 1).text() and "missing" in p.tbl.item(2, 3).text() and p.par.rowCount() == 2
    assert p.live.item(6, 1).text() == "-"
    rep.update({f"cal {b} show": CAL.format(1) for b in "ABC"})
    w.read_health()
    wait(lambda: "Fully calibrated" in p.head.text() and "missing" not in w.btn_status.text())

    seen = []
    answer("Start stream", seen)        # a move without the stream
    w.move("ctrl A pos 1.000")
    wait(lambda: seen and len(w.buf["t"]) == 19)
    assert "stream is running" in seen[0] and "stream on" in f.lines
    answer("OK", seen)                  # any other refusal
    w.move("ctrl B force 1.00")
    wait(lambda: len(seen) == 2)
    assert seen[1].startswith("no force calibration")

    next(b for b in w.findChildren(QtWidgets.QPushButton) if b.text() == "Waving").click()
    wait(lambda: "ctrl wave" in f.lines)
    [b for b in w.findChildren(QtWidgets.QPushButton) if b.text() == "Rewind"][2].click()
    wait(lambda: "ctrl C rewind" in f.lines)

    answer("Keep streaming", seen)      # stopping with an arm down
    w.btn_stream.click()
    wait(lambda: len(seen) == 3)
    assert "arm A (1.0 mm)" in seen[2] and "arm B" not in seen[2]
    assert w.btn_stream.isChecked() and "stream off" not in f.lines
    answer("Park arms, then stop", seen)
    w.btn_stream.click()
    wait(lambda: "stream off" in f.lines)
    assert f.lines.index("ctrl park") < f.lines.index("stream off") and not w.btn_stream.isChecked()
    w._zero_done(ps_gui.Reply(True, "zero=1", []))
    wait(lambda: not w.buf["t"])        # the plots start again
    w.close()
    assert w.sw_info.text().startswith("10 levels: 0.5, 1, 1.5") and "2 min 10 s" in w.sw_info.text()
    w.sw_levels.setText("1:0:3")
    assert "first:step:last" in w.sw_info.text()
    f.close()


if __name__ == "__main__":
    test_status_window_and_popups()
    print("ok test_status_window_and_popups")
    test_disabled_without_device_and_csv_header()
    print("ok test_disabled_without_device_and_csv_header")
    test_wifi_window_and_lost_link()
    print("ok test_wifi_window_and_lost_link")
