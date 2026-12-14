"""Transport + request/response helper for the PulseSensor ASCII protocol.

Protocol (see docs/Firmware_Plan.md):
    host -> device : "<cmd> [args]\\n"
    device -> host : data lines..., then "OK ..." or "ERR <code> <text>"
    async          : "#EVT ..." lines, ESP-IDF log lines ("I (123) tag: ...")
"""
from __future__ import annotations

import json
import os
import re
import socket
import threading
import time
from dataclasses import dataclass, field
from queue import Empty, Queue
from urllib.parse import unquote

import serial
import serial.tools.list_ports

ESPRESSIF_VID = 0x303A
TCP_PORT = 3333
DEFAULT_HOST = "tcp://pulsesensor.local:3333"
KEEPALIVE_S = 1.0           # the device drops a client that is silent for 5 s
STATE_FILE = os.path.join(os.path.expanduser("~"), ".pulsesensor.json")


def host_url(name: str) -> str:
    return f"tcp://{name}.local:{TCP_PORT}"


def known_devices() -> dict[str, str | None]:
    """Devices seen before: name -> last IP, used when <name>.local does not resolve."""
    try:
        with open(STATE_FILE, encoding="utf-8") as f:
            d = json.load(f)
        if "devices" not in d:                  # older file, one device
            return {"pulsesensor": d.get("last_ip")}
        return dict(d["devices"])
    except (OSError, ValueError, AttributeError, TypeError):
        return {}


def remember_device(name: str | None, ip: str | None = None, forget: str | None = None):
    """Add or update a device; forget = its previous name."""
    old = known_devices()
    new = {k: v for k, v in old.items() if k != forget}
    if name:
        new[name] = ip or new.get(name)
    if new != old:
        try:
            with open(STATE_FILE, "w", encoding="utf-8") as f:
                json.dump({"devices": new}, f)
        except OSError:
            pass                    # only a convenience


class KeepAlive:
    """Writes whole lines, and an empty line every second: the device ignores it, but knows
    that the program is there. It does not count as `ping`, so the control watchdog still
    notices a hung application."""

    def start_keepalive(self):
        self._wlock = threading.Lock()
        self._closed = threading.Event()
        threading.Thread(target=self._keepalive, daemon=True).start()

    def _keepalive(self):
        while not self._closed.wait(KEEPALIVE_S):
            try:
                self.write(b"\n")
            except Exception:       # noqa: BLE001 - the reader reports it
                return

    def write(self, b: bytes):
        with self._wlock:
            self._send(b)

    def close(self):
        self._closed.set()
        self._close()


class SerialTransport(KeepAlive):
    def __init__(self, port: str, baud: int):
        # DTR/RTS low before opening: on the USB-Serial-JTAG they drive EN/IO0,
        # and the default (asserted) lines can reset the S3 or strap it into download mode.
        self.ser = serial.Serial(None, baud, timeout=0.05, write_timeout=3)
        self.ser.port = port
        self.ser.dtr = False
        self.ser.rts = False
        self.ser.open()
        self.start_keepalive()

    def read(self, n: int) -> bytes:
        return self.ser.read(n)

    def _send(self, b: bytes):
        self.ser.write(b)

    def _close(self):
        self.ser.close()


class TcpTransport(KeepAlive):
    """Same read/write/close surface as pyserial, over the device's TCP server."""

    def __init__(self, host: str, port: int):
        # The device is IPv4 only; asking for IPv6 too makes Windows mDNS lookups slow.
        self.ip = socket.getaddrinfo(host, port, socket.AF_INET, socket.SOCK_STREAM)[0][4][0]
        self.sock = socket.create_connection((self.ip, port), timeout=5)
        self.sock.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
        self.sock.settimeout(0.05)
        self.start_keepalive()

    def read(self, n: int) -> bytes:
        try:
            d = self.sock.recv(n)
        except socket.timeout:
            return b""
        if not d:
            raise OSError("connection closed by the device")
        return d

    def _send(self, b: bytes):
        end = time.monotonic() + 5
        while b:
            try:
                b = b[self.sock.send(b):]
            except socket.timeout:
                if time.monotonic() > end:
                    raise OSError("the device does not accept data") from None

    def _close(self):
        self.sock.close()


def is_network(port: str) -> bool:
    return port.startswith("tcp://") or (":" in port and not port.upper().startswith("COM"))


def split_url(url: str) -> tuple[str, int]:
    host, _, port = url.removeprefix("tcp://").partition(":")
    return host, int(port or TCP_PORT)


def quote(s: str) -> str:
    """Quote a command argument that may contain spaces (WiFi names, passwords)."""
    if any(ord(c) < 0x20 for c in s):
        raise ValueError("control characters are not allowed")
    return '"' + s.replace("\\", "\\\\").replace('"', '\\"') + '"'


def parse_kv(line: str) -> dict[str, str]:
    """'key=value ...' -> dict, undoing the device's percent-encoding."""
    return {k: unquote(v) for k, v in (t.split("=", 1) for t in line.split() if "=" in t)}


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
        return parse_kv(self.status)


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
        self.network = is_network(port)
        self.name: str | None = None    # on the network (None: older firmware)
        if self.network:
            self._open_network(port)
        else:
            self.ser = SerialTransport(port, baud)
            self._start()
            self.command("echo off", timeout=1.0, check=False)
            r = self.command("ver", timeout=1.0, check=False)
            if r.ok and r.status.startswith("PulseScale"):
                self.close()
                raise RuntimeError(f"{port} is the force scale, not a PulseSensor: choose another port")
            self.name = r.kv().get("name")
            remember_device(self.name)

    def _open_network(self, url: str):
        host, tcp_port = split_url(url)
        hosts = [host]
        want = host.removesuffix(".local").lower() if host.endswith(".local") else None
        ip = known_devices().get(want)
        if ip:
            hosts.append(ip)
        errors = []
        for h in hosts:
            try:
                self.ser = TcpTransport(h, tcp_port)
            except OSError as e:
                errors.append(f"{h}: {e}")
                continue
            self._start()
            # > 5 s: the device may first have to notice that a previous client is gone
            r = self.command("ver", timeout=8.0, check=False)
            mine = r.ok and r.status.startswith("PulseSensor")
            self.name = r.kv().get("name") if mine else None
            if mine and (not want or not self.name or self.name == want):
                self.ip = self.ser.ip
                remember_device(self.name or want, self.ip)
                return
            self.close()
            # the remembered IP may belong to something else now
            if mine:
                errors.append(f"{h}: this is another device, '{self.name}'")
            elif r.ok:
                errors.append(f"{h}: not a PulseSensor")
            else:
                errors.append(f"{h}: connected but no answer ({r.status}). "
                              "Is another program connected to the device?")
                if self.ser.ip == ip:
                    break                   # same address: no need to ask twice
        raise ConnectionError("\n".join(errors))

    def _start(self):
        self._rx: Queue[str] = Queue()
        self._cmd_lock = threading.Lock()
        self._stop = False
        self.lost: str | None = None    # reason, once the connection broke
        self.on_lost = None         # callback(reason), from the reader thread
        self.last_rx = time.monotonic()
        self.cmd_timeout = 0.0      # of the command in progress (0 = none)
        self.on_async = None        # callback(line) for #EVT / log lines
        self.on_sample = None       # callback(Sample) for $D lines
        self.header: list[str] = []
        self.scale: dict[str, float] = {}
        self.zero: dict[str, float] = {}   # pressure zero (hPa per lane) the firmware subtracts
        self.zero_set = False
        self._t = threading.Thread(target=self._reader, daemon=True)
        self._t.start()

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
            except Exception as e:      # noqa: BLE001 - pyserial raises TypeError too when unplugged
                if not self._stop:
                    self._set_lost(str(e) or type(e).__name__)
                break
            if not chunk:
                continue
            self.last_rx = time.monotonic()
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

    def _set_lost(self, reason: str):
        self.lost = reason
        if self.on_lost:
            self.on_lost(reason)

    def write_line(self, line: str):
        self.ser.write((line.strip() + "\n").encode())

    def command(self, line: str, timeout: float = 3.0, check: bool = True) -> Reply:
        """Send one command and wait for OK/ERR. Thread-safe (one command at a time)."""
        with self._cmd_lock:
            self.cmd_timeout = timeout
            try:
                return self._command(line, timeout, check)
            finally:
                self.cmd_timeout = 0.0

    def _command(self, line: str, timeout: float, check: bool) -> Reply:
        while not self._rx.empty():         # drop stale lines
            self._rx.get_nowait()
        try:
            if self.lost:
                raise OSError(self.lost)
            self.write_line(line)
        except OSError as e:
            if check:
                raise
            return Reply(False, f"connection lost: {e}")
        lines: list[str] = []
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            try:
                ln = self._rx.get(timeout=0.05)
            except Empty:
                if self.lost:
                    if check:
                        raise ConnectionError(f"{line!r}: connection lost: {self.lost}")
                    return Reply(False, f"connection lost: {self.lost}", lines)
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
