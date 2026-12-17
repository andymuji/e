"""The wheel test's link to a Pico over the Pico's own Wi-Fi.

Looks like the serial port wheel_test.Link expects: write() takes a command
line, read() gives back whole lines from the Pico. The messages and why each
field is there are documented in robot/firmware/pico_base/wifi_logic.py.

BENCH TEST ONLY, wheels in the air: see wheel_test_site.py and AGENTS.md.
"""

from __future__ import annotations

import hashlib
import hmac
import json
from pathlib import Path
import socket
import time

from robot_base.protocol import EncoderReport, parse_pico_line, seal

SETTINGS = Path.home() / "pico-kit" / "wifi.json"  # Made by pico.py load-wifi.
PICO = ("192.168.4.1", 5005)  # The address MicroPython gives its own Wi-Fi.
HELLO_AFTER = 0.4  # Silence after which to ask again; under the Pico's 0.5 s limit.
LOST_AFTER = 1.0


def sign(key: bytes, text: str) -> bytes:
    payload = text.encode()
    return payload + b" " + _signature(key, payload)


def _signature(key: bytes, payload: bytes) -> bytes:
    return hmac.new(key, payload, hashlib.sha256).hexdigest()[:32].encode()


class WifiPort:
    def __init__(self, key: bytes, link=None, clock=time.monotonic) -> None:
        self.key = key
        self.clock = clock
        if link is None:
            link = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
            link.setblocking(False)
        self.link = link
        self.boot: str | None = None
        self.number = 0
        self.pico_ms = 0
        self.heard: float | None = None

    @classmethod
    def from_settings(cls, path: Path) -> WifiPort:
        try:
            return cls(bytes.fromhex(json.loads(path.read_text())["key"]))
        except FileNotFoundError:
            raise SystemExit("Load the Pico first: robot/scripts/pico.py load-wifi") from None

    def alive(self) -> bool:
        return self._heard_within(LOST_AFTER)

    def _heard_within(self, seconds: float) -> bool:
        return self.heard is not None and self.clock() - self.heard < seconds

    def write(self, data: bytes) -> None:
        if self._heard_within(HELLO_AFTER):
            self.number += 1
            line = data.decode().strip()
            text = f"C {self.boot} {self.number} {self.pico_ms} {line}"
        else:
            text = "H"
        try:
            self.link.sendto(sign(self.key, text), PICO)
        except OSError:
            pass  # Not on the Pico's Wi-Fi right now. It can come back.

    def read(self, _size: int) -> bytes:
        lines = []
        for _ in range(100):
            try:
                data = self.link.recvfrom(512)[0]
            except OSError:  # Nothing waiting, or no Wi-Fi.
                break
            lines.extend(self._open(data))
        return "".join(f"{line}\n" for line in lines).encode()

    def _open(self, data: bytes) -> list[str]:
        payload, _, signature = data.rpartition(b" ")
        if not hmac.compare_digest(_signature(self.key, payload), signature):
            return []
        fields = payload.decode().split(" ", 3)
        if len(fields) != 4 or fields[0] != "R":
            return []
        _, boot, last, line = fields
        lines = [line]
        if boot != self.boot:
            if self.boot is not None:
                lines.insert(0, seal("B wifi-restart"))
            self.boot, self.number = boot, 0
        self.number = max(self.number, int(last))
        try:
            report = parse_pico_line(line)
        except ValueError:
            return []
        if isinstance(report, EncoderReport):
            self.pico_ms, self.heard = report.ms, self.clock()
        return lines

    def close(self) -> None:
        self.link.close()
