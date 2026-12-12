"""Transport + request/response helper for the PulseSensor ASCII protocol.

Protocol (see docs/Firmware_Plan.md):
    host -> device : "<cmd> [args]\\n"
    device -> host : data lines..., then "OK ..." or "ERR <code> <text>"
    async          : "#EVT ..." lines, ESP-IDF log lines ("I (123) tag: ...")
"""
from __future__ import annotations

import re
import socket
import threading
import time
from dataclasses import dataclass, field
from queue import Empty, Queue

import serial
import serial.tools.list_ports

ESPRESSIF_VID = 0x303A
TCP_PORT = 3333
DEFAULT_HOST = "tcp://pulsesensor.local:3333"


class TcpTransport:
    """Same read/write/close surface as pyserial, over the device's TCP server."""

    def __init__(self, url: str):
        hostport = url[len("tcp://"):] if url.startswith("tcp://") else url
        host, _, port = hostport.partition(":")
        self.sock = socket.create_connection((host, int(port or TCP_PORT)), timeout=5)
        self.sock.settimeout(0.05)
        self.sock.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)

    def read(self, n: int) -> bytes:
        try:
            d = self.sock.recv(n)
        except socket.timeout:
            return b""
        if not d:
            raise OSError("connection closed by device")
        return d

    def write(self, b: bytes):
        self.sock.sendall(b)

    def close(self):
        self.sock.close()


def is_network(port: str) -> bool:
    return port.startswith("tcp://") or (":" in port and not port.upper().startswith("COM"))
_LOG_RE = re.compile(r"^(\x1b\[[0-9;]*m)?[EWIDV] \(\d+\) ")


def find_port() -> str | None:
    """Return the first USB-Serial-JTAG port of an ESP32-S3."""
    for p in serial.tools.list_ports.comports():
        if p.vid == ESPRESSIF_VID:
            return p.device
    return None


@dataclass
class Reply:
    ok: bool
    status: str                     # text after OK / ERR
    lines: list[str] = field(default_factory=list)

    def kv(self) -> dict[str, str]:
        """Parse 'key=value' tokens of the status line."""
        return dict(t.split("=", 1) for t in self.status.split() if "=" in t)


class Sample(dict):
    """One stream frame: column name -> int (raw units, see Device.scale)."""

    @property
    def flags(self) -> int:
        return self["flags"]


def parse_sample(line: str, header: list[str]) -> Sample | None:
    parts = line.split(",")[1:]
    if len(parts) != len(header):
        return None
    try:
        vals = [int(v) for v in parts[:-1]] + [int(parts[-1], 16)]
    except ValueError:
        return None
    return Sample(zip(header, vals))


class Device:
    def __init__(self, port: str | None = None, baud: int = 115200):
        port = port or find_port()
        if not port:
            raise RuntimeError("no ESP32-S3 USB port found (VID 0x303A); pass --port")
        self.port = port
        if is_network(port):
            self.ser = TcpTransport(port)
        else:
            # DTR/RTS low before opening: on the USB-Serial-JTAG they drive EN/IO0,
            # and the default (asserted) lines can reset the S3 or strap it into download mode.
            self.ser = serial.Serial(None, baud, timeout=0.05)
            self.ser.port = port
            self.ser.dtr = False
            self.ser.rts = False
            self.ser.open()
        self._rx: Queue[str] = Queue()
        self._cmd_lock = threading.Lock()
        self._stop = False
        self.on_async = None        # callback(line) for #EVT / log lines
        self.on_sample = None       # callback(Sample) for $D lines
        self.header: list[str] = []
        self.scale: dict[str, float] = {}
        self.zero: dict[str, float] = {}   # pressure zero (hPa per lane) the firmware subtracts
        self.zero_set = False
        self._t = threading.Thread(target=self._reader, daemon=True)
        self._t.start()
        self.command("echo off", timeout=1.0, check=False)

    def close(self):
        self._stop = True
        self._t.join(timeout=1)
        self.ser.close()

    def __enter__(self):
        return self

    def __exit__(self, *exc):
        self.close()

    def _reader(self):
        buf = b""
        while not self._stop:
            try:
                chunk = self.ser.read(512)
            except (serial.SerialException, OSError):
                break
            if not chunk:
                continue
            buf += chunk
            while b"\n" in buf:
                raw, buf = buf.split(b"\n", 1)
                line = raw.decode(errors="replace").rstrip("\r")
                if line.startswith("$D,"):
                    if self.on_sample and self.header:
                        s = parse_sample(line, self.header)
                        if s is not None:
                            self.on_sample(s)
                    continue
                if line.startswith("#HDR "):
                    self.header = line[5:].split(",")
                    continue
                if line.startswith("#SCALE "):
                    self.scale = {k: float(v) for k, v in
                                  (t.split("=", 1) for t in line[7:].split() if "=" in t)}
                    continue
                if line.startswith("#ZERO "):
                    kv = dict(t.split("=", 1) for t in line[6:].split() if "=" in t)
                    self.zero_set = kv.pop("set", "0") == "1"
                    self.zero = {k: float(v) for k, v in kv.items()}
                    continue
                if line.startswith("#EVT") or _LOG_RE.match(line):
                    if self.on_async:
                        self.on_async(line)
                    continue
                self._rx.put(line)

    def write_line(self, line: str):
        self.ser.write((line.strip() + "\n").encode())

    def command(self, line: str, timeout: float = 3.0, check: bool = True) -> Reply:
        """Send one command and wait for OK/ERR. Thread-safe (one command at a time)."""
        with self._cmd_lock:
            return self._command(line, timeout, check)

    def _command(self, line: str, timeout: float, check: bool) -> Reply:
        while not self._rx.empty():         # drop stale lines
            self._rx.get_nowait()
        self.write_line(line)
        lines: list[str] = []
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            try:
                ln = self._rx.get(timeout=0.05)
            except Empty:
                continue
            if ln.startswith("OK"):
                return Reply(True, ln[2:].strip(), lines)
            if ln.startswith("ERR"):
                r = Reply(False, ln[3:].strip(), lines)
                if check:
                    raise RuntimeError(f"{line!r}: ERR {r.status}")
                return r
            if ln.strip():
                lines.append(ln)
        if check:
            raise TimeoutError(f"{line!r}: no reply within {timeout}s")
        return Reply(False, "timeout", lines)
