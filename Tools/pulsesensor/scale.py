"""Force scale: the PulseSensorSerialScale firmware (load cell + HX711 on an ESP32-S3).

It speaks the same protocol as the PulseSensor. It keeps its zero and calibration in its own
NVS and streams '$D,<t_ms>,<raw>,<uN>,<flags>', about 10 per second.
"""
from __future__ import annotations

import time
from collections import deque

from .link import Device, Reply, SerialTransport, TcpTransport, is_network, split_url

UNCAL, OVERLOAD = 0x1, 0x2          # stream flags
G = 9.80665
NO_DATA_S = 1.0


class ForceScale(Device):
    def __init__(self, port: str):
        self.port = port
        self.network = is_network(port)         # only used by the tests
        self.name = "PulseScale"
        self.ser = TcpTransport(*split_url(port)) if self.network else SerialTransport(port, 115200)
        self._start()
        self.identified = False
        self.vals: deque = deque(maxlen=1000)   # (time, N, raw, flags)
        self.on_sample = lambda s: self.vals.append((time.monotonic(), s["uN"] * 1e-6, s["raw"], s.flags))
        self.command("echo off", timeout=1.0, check=False)
        r = self.command("ver", timeout=2.0, check=False)
        if not (r.ok and r.status.startswith("PulseScale")):
            self.close()
            raise RuntimeError(f"{port} is not the force scale (it answered: {r.status})")
        self.identified = True
        self.command("stream on")

    def set_zero(self) -> Reply:
        return self.command("zero", timeout=5.0, check=False)

    def calibrate(self, grams: float) -> Reply:
        return self.command(f"cal {grams:g}", timeout=5.0, check=False)

    def recent(self, seconds: float) -> list:
        now = time.monotonic()
        return [v for v in list(self.vals) if now - v[0] <= seconds]

    def state(self) -> str:
        """'ok', or why there is no valid force now."""
        if self.lost:
            return f"connection lost: {self.lost}"
        v = self.recent(NO_DATA_S)
        if not v:
            return "no data from the HX711: check its wiring"
        if v[-1][3] & OVERLOAD:
            return "overloaded, or load cell not connected"
        if v[-1][3] & UNCAL:
            return "not calibrated"
        return "ok"

    def mean(self, seconds: float) -> float:
        """Mean force (N) over the last `seconds`. Raises if it is not valid."""
        st = self.state()
        v = self.recent(seconds)
        if st == "ok" and any(x[3] for x in v):
            st = "overloaded during the measurement"
        if st == "ok" and len(v) < 2:
            st = "too few readings"
        if st != "ok":
            raise RuntimeError(f"force scale: {st}")
        return sum(x[1] for x in v) / len(v)

    def close(self):
        if self.identified and not self.lost:
            self.command("stream off", timeout=1.0, check=False)
        super().close()
