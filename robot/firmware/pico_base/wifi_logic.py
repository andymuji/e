"""The rules for taking wheel commands over the Pico's own Wi-Fi.

Used only when wifi_config.py is on the Pico, which robot/scripts/pico.py
puts there with `load-wifi`. Bench test, wheels in the air: these commands
skip robot_safety (see AGENTS.md). Like base_logic.py this holds no hardware,
so the tests run it on a PC. The Mac's half is robot_base/wifi_port.py.

Every datagram is text with a signature: HMAC-SHA256 of the rest under a key
only this Pico and that Mac hold, first 32 hex digits.

    Mac -> Pico   H <sig>                        "are you there?"
                  C <boot> <seq> <ms> <line> <sig>
    Pico -> Mac   R <boot> <seq> <line> <sig>

<line> is exactly the line base_logic.py documents for USB. <boot> is random
at each start and <seq> must grow, so a recorded command cannot be replayed.
<ms> is the Pico's own clock from the last report the Mac heard: a command
held up in a queue somewhere is refused rather than acted on late.

Anything that fails these checks is ignored, not obeyed and not a stop: the
0.25 s command timeout in base_logic.py then stops the wheels.
"""

import binascii
import hashlib

import base_logic

PORT = 5005
DATAGRAM_MAX = 160
MAX_AGE_MS = 500  # Oldest clock reading a command may be based on.
_BLOCK = 64


def signature(key, payload):
    """HMAC-SHA256; MicroPython has sha256 but no hmac module."""
    if len(key) > _BLOCK:
        raise ValueError("key too long")
    key = key + bytes(_BLOCK - len(key))
    inner = hashlib.sha256(bytes(b ^ 0x36 for b in key) + payload).digest()
    outer = hashlib.sha256(bytes(b ^ 0x5C for b in key) + inner).digest()
    return binascii.hexlify(outer)[:32]


def sign(key, text):
    payload = text.encode()
    return payload + b" " + signature(key, payload)


def verify(key, data):
    """The text of a datagram, or None if it was not signed with our key."""
    if not 34 <= len(data) <= DATAGRAM_MAX or data[-33:-32] != b" ":
        return None
    payload = data[:-33]
    difference = 0
    for ours, theirs in zip(signature(key, payload), data[-32:]):
        difference |= ours ^ theirs
    return None if difference else payload.decode()


class WifiGuard:
    """Decides which datagrams are commands to act on."""

    def __init__(self, key, boot):
        if len(key) < 16:
            raise ValueError("key too short")
        self.key = key
        self.boot = boot
        self.last = 0

    def receive(self, data, now_ms):
        """(kind, line): ("hello", None), ("command", line) or (None, None)."""
        text = verify(self.key, data)
        if text is None:
            return None, None
        if text == "H":
            return "hello", None
        fields = text.split(" ", 4)
        if len(fields) != 5 or fields[0] != "C" or fields[1] != self.boot:
            return None, None
        try:
            number, based_on = int(fields[2]), int(fields[3])
        except ValueError:
            return None, None
        if number <= self.last:
            return None, None
        self.last = number
        if not 0 <= base_logic.ticks_diff(now_ms, based_on) <= MAX_AGE_MS:
            return None, None
        return "command", fields[4]

    def wrap(self, line):
        return sign(self.key, f"R {self.boot} {self.last} {line}")
