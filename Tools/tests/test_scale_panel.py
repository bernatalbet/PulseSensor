"""Force scale in the Calibration tab, off screen, against a fake scale and the simulated device."""
import os
import sys
import threading
import time

os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")
sys.path.insert(0, os.path.dirname(__file__))
from test_gui_wifi import FakeDevice, app, wait  # noqa: E402

import ps_gui  # noqa: E402
from pulsesensor import calrun  # noqa: E402
from sim_device import SimDevice  # noqa: E402
from pyqtgraph.Qt import QtWidgets  # noqa: E402

Box = QtWidgets.QMessageBox


class FakeScale(FakeDevice):
    """force() -> N on the cell. Streams like the firmware: 10 Hz, zero and calibration inside."""

    def __init__(self, force):
        self.force, self.flags, self.sending, self.tare = force, 1, True, 0.0
        super().__init__(name="PulseScale", replies={
            "stream on": "#HDR t_ms,raw,uN,flags\nOK\n", "zero": self._zero, "cal 500": self._cal,
            "cal 20": "ERR small is the known weight on the scale?\n"})
        threading.Thread(target=self._stream, daemon=True).start()

    def _zero(self):
        self.tare = self.force()
        return "OK cal=1\n"

    def _cal(self):
        self.flags = 0
        return "OK cal=1\n"

    def _stream(self):
        while True:
            time.sleep(0.1)
            if self.client and self.sending and "stream on" in self.lines:
                uN = 0 if self.flags else round((self.force() - self.tare) * 1e6)
                try:
                    self.client.sendall(f"$D,0,1234,{uN},{self.flags:x}\n".encode())
                except OSError:
                    pass


def test_scale_panel_and_force_run():
    import tempfile
    calrun.CALIB_DIR = tempfile.mkdtemp()
    warned = []
    Box.warning = staticmethod(lambda *a, **k: warned.append(a[2]))
    Box.question = staticmethod(lambda *a, **k: Box.StandardButton.Yes)
    Box.open = lambda self: warned.append(self.text())
    dev = SimDevice(cord=True, tension_sign=-1, contact_mm=1.5, rubber_k=3.0)
    f = FakeScale(lambda: 2.0 + dev.true_force("A"))        # 2 N of rubber and plate on it
    w = ps_gui.MainWindow()
    w.show()
    p = w.scale_panel
    assert not p.btn_zero.isEnabled() and not w.btn_cf.isEnabled()

    other = FakeDevice()                                    # a PulseSensor instead of the scale
    p.connect_to(other.url())
    wait(lambda: warned)
    assert "not the force scale" in warned.pop() and "stream off" not in other.lines and p.scale is None
    other.close()

    p.connect_to(f.url())
    wait(lambda: p.lbl.text() == "not calibrated" and p.btn_cal.isEnabled())
    p.grams.setValue(20)
    p.btn_cal.click()
    wait(lambda: warned)
    assert "is the known weight on" in warned.pop()
    p.grams.setValue(500)
    p.btn_cal.click()
    wait(lambda: "2.000 N" in p.lbl.text() and "203.9 g" in p.lbl.text())
    p.btn_zero.click()
    wait(lambda: ">0.000 N" in p.lbl.text())
    assert p.ready() and not w.btn_cf.isEnabled()           # no PulseSensor connected

    w.status_timer.stop()                                   # SimDevice has no link to poll
    w.dev = dev
    dev.on_sample = w.coll
    w._enable_device_ui(True)
    assert w.btn_cf.isEnabled()
    w.cf_step.setValue(0.4)
    w.cf_settle.setValue(1.0)
    w.cf_fmax.setValue(2.5)
    w.btn_rail.blockSignals(True)
    w.btn_rail.setChecked(True)
    w._cal_run_force()
    assert not p.btn_zero.isEnabled() and not p.btn_conn.isEnabled()        # locked during a run
    wait(lambda: not w.cal_busy, 60)
    res, _ = calrun.load_latest("A", "force")
    assert res and 2.5 <= res["f_max_N"] < 4.5, w.cal_log.toPlainText()
    assert res["from_pressure"]["rms_N"] < 0.1 and p.btn_zero.isEnabled()

    w._cal_run_force()                                      # the HX711 fails during a run
    time.sleep(0.5)
    f.sending = False
    wait(lambda: not w.cal_busy, 20)
    assert "no data from the HX711" in w.cal_log.toPlainText()
    wait(lambda: not w.btn_cf.isEnabled())
    f.client.close()
    f.close()
    w.dev = None
    w.close()
    dev.close()


if __name__ == "__main__":
    test_scale_panel_and_force_run()
    print("ok")
