"""Network transport tests against a fake device: python -m pytest Tools/tests  (or run directly)."""
import os
import socket
import sys
import tempfile
import threading
import time

sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))
from pulsesensor import link  # noqa: E402
from pulsesensor.link import Device, parse_kv, quote  # noqa: E402

link.STATE_FILE = os.path.join(tempfile.mkdtemp(), "state.json")      # not the user's file


class FakeDevice:
    """TCP server with the firmware's rules: one client, dropped after `silence` seconds."""

    def __init__(self, name="PulseSensor", silence=2.5, replies=None):
        self.name, self.silence, self.replies = name, silence, replies or {}
        self.mute = False
        self.lines, self.blank, self.dropped = [], 0, 0
        self.ls = socket.create_server(("127.0.0.1", 0))
        self.port = self.ls.getsockname()[1]
        self.client = None
        threading.Thread(target=self._run, daemon=True).start()

    def _run(self):
        while True:
            try:
                c, _ = self.ls.accept()
            except OSError:
                return
            self.client = c
            c.settimeout(self.silence)
            try:
                c.sendall(b"#EVT ready\n")
                buf = b""
                while d := c.recv(256):
                    buf += d
                    while b"\n" in buf:
                        raw, buf = buf.split(b"\n", 1)
                        self._line(c, raw.decode())
            except socket.timeout:
                self.dropped += 1
            except OSError:
                pass
            c.close()

    def _line(self, c, ln):
        if not ln:
            self.blank += 1
            return
        self.lines.append(ln)
        if self.mute:
            return
        out = f"OK {self.name} 0.1.0\n" if ln == "ver" else self.replies.get(ln, "OK\n")
        c.sendall((out() if callable(out) else out).encode())

    def url(self, host="127.0.0.1"):
        return f"tcp://{host}:{self.port}"

    def close(self):
        self.ls.close()
        if self.client:
            self.client.close()


def test_keepalive_holds_the_link():
    f = FakeDevice()
    with Device(f.url()) as d:
        time.sleep(4)                           # longer than the silence limit
        assert d.command("ping").ok
        assert f.dropped == 0 and f.blank >= 3
    f.close()


def test_lost_is_reported_once_and_commands_fail_fast():
    f = FakeDevice()
    d = Device(f.url())
    why = []
    d.on_lost = why.append
    f.client.shutdown(socket.SHUT_RDWR)
    time.sleep(0.5)
    assert len(why) == 1 and d.lost
    t = time.monotonic()
    r = d.command("status", timeout=5, check=False)
    assert not r.ok and "connection lost" in r.status and time.monotonic() - t < 1
    d.close()
    f.close()


def test_close_is_not_a_loss():
    f = FakeDevice()
    d = Device(f.url())
    why = []
    d.on_lost = why.append
    d.close()
    assert not why
    f.close()


def test_fallback_to_last_ip():
    f = FakeDevice()
    link.remember_device("no-such-device-ps", "127.0.0.1")
    with Device(f.url("no-such-device-ps.local")) as d:
        assert d.ip == "127.0.0.1"
    f.name = "PulseSensor 0.1.0 name=left-arm"          # the IP now belongs to our other device
    try:
        Device(f.url("no-such-device-ps.local"))
        raise AssertionError("connected to the wrong device")
    except ConnectionError as e:
        assert "another device, 'left-arm'" in str(e)
    with Device(f.url()) as d:                          # by IP: any device is fine
        assert d.name == "left-arm"
    assert link.known_devices()["left-arm"] == "127.0.0.1"
    link.remember_device("right", "127.0.0.1", forget="left-arm")
    assert "left-arm" not in link.known_devices() and "right" in link.known_devices()
    other = FakeDevice(name="Toaster")
    try:
        Device(other.url("no-such-device-ps.local"))
        raise AssertionError("connected to something else")
    except ConnectionError as e:
        assert "not a PulseSensor" in str(e)
    f.close()
    other.close()


def test_quote_and_kv():
    assert quote('a "b" \\c') == '"a \\"b\\" \\\\c"'
    assert parse_kv("net ssid=My%20Home%25 rssi=-50") == {"ssid": "My Home%", "rssi": "-50"}


if __name__ == "__main__":
    for name, fn in list(globals().items()):
        if name.startswith("test_"):
            fn()
            print("ok", name)
