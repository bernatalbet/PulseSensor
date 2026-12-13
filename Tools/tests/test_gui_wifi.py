"""GUI connection handling and WiFi window, off screen, against a fake device."""
import os
import sys
import time

os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")
sys.path.insert(0, os.path.dirname(__file__))
sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))
from test_link import FakeDevice  # noqa: E402  (also redirects the state file)

import ps_gui  # noqa: E402
from pyqtgraph.Qt import QtWidgets  # noqa: E402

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
    f = FakeDevice(replies={"wifi": lambda: state["wifi"], "wifi scan": SCAN, "wifi list": "OK n=0 max=4\n",
                            "status": "OK usb=0 rail=0 vbat_mv=4000 imu=0x70 wake=usb\n"})
    w = ps_gui.MainWindow()
    w.show()
    w._connect(f.url())
    wait(lambda: w.dev)
    p = w.wifi
    p.show()
    wait(lambda: "off" in p.lbl.text())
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
    assert not [ln for ln in f.lines if ln.startswith(("ctrl", "stream on", "motor"))]
    w.close()
    f.close()


HDR = ("#HDR seq,t_us," + ",".join(f"p{b}{i}" for b in "ABC" for i in (1, 2, 3)) + ",ax,ay,az,gx,gy,gz,"
       + ",".join(f"{b}{r}_{a}" for b in "ABC" for r in "sp" for a in "xyza") + ",flags\n"
       "#SCALE rate_hz=200 p_lsb_per_hpa=2048\n#ZERO set=0 A1=0\n")
ROWS = "".join(f"$D,{n},{n * 5000}," + ",".join(["7"] * 39) + ",0\n" for n in range(50))


def test_disabled_without_device_and_csv_header():
    f = FakeDevice(replies={"stream on": HDR + "OK stream=1\n" + ROWS, "status": "OK rail=1 vbat_mv=4000\n"})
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


if __name__ == "__main__":
    test_disabled_without_device_and_csv_header()
    print("ok test_disabled_without_device_and_csv_header")
    test_wifi_window_and_lost_link()
    print("ok test_wifi_window_and_lost_link")
