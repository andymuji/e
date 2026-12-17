"""Both halves of the Wi-Fi link together: the Mac's port, the Pico's rules."""

import importlib
from pathlib import Path
import sys
import unittest

from robot_base.protocol import format_motor_line
from robot_base.wheel_test_site import HeldLink
from robot_base.wifi_port import LOST_AFTER, WifiPort, sign

FIRMWARE = Path(__file__).resolve().parents[4] / "firmware" / "pico_base"
sys.path.insert(0, str(FIRMWARE))
base_logic = importlib.import_module("base_logic")
wifi_logic = importlib.import_module("wifi_logic")
sys.path.remove(str(FIRMWARE))

KEY = bytes(range(32))
FORWARD = (format_motor_line((200,) * 4) + "\n").encode()


class FakeAir:
    """Carries datagrams both ways between a WifiPort and a WifiGuard."""

    def __init__(self) -> None:
        self.now = 100.0
        self.up, self.down = [], []
        self.restart("boot1")
        self.port = WifiPort(KEY, link=self, clock=lambda: self.now)

    def restart(self, boot):
        self.guard = wifi_logic.WifiGuard(KEY, boot)
        self.logic = base_logic.BaseLogic()

    def ms(self):
        return int(self.now * 1000)

    def sendto(self, data, _address):
        self.up.append(data)

    def recvfrom(self, _size):
        if not self.down:
            raise BlockingIOError
        return self.down.pop(0), None

    def close(self):
        pass

    def pico(self):
        """One pass of the Pico: take what arrived, then report."""
        sent, self.up = self.up, []
        for data in sent:
            kind, line = self.guard.receive(data, self.ms())
            if kind == "command":
                self.logic.on_line(line, self.ms())
        enabled, _ = self.logic.outputs(self.ms())
        self.down.append(
            self.guard.wrap(base_logic.format_report(self.ms(), enabled, (0,) * 4))
        )
        return enabled

    def step(self):
        self.port.write(FORWARD)
        enabled = self.pico()
        self.port.read(4096)
        self.now += 0.05
        return enabled


class WifiLinkTests(unittest.TestCase):
    def setUp(self) -> None:
        self.air = FakeAir()

    def test_says_hello_then_drives(self) -> None:
        self.assertFalse(self.air.port.alive())
        self.assertFalse(self.air.step())
        self.assertTrue(self.air.port.alive())
        self.assertTrue(self.air.step())
        self.assertEqual(self.air.logic.commands, (200,) * 4)

    def test_silence_stops_the_wheels_and_shows_as_lost(self) -> None:
        self.air.step()
        self.air.step()
        self.air.now += 0.3
        self.assertFalse(self.air.pico())
        self.air.now += LOST_AFTER
        self.assertFalse(self.air.port.alive())
        self.assertFalse(HeldLink(self.air.port).connected())

    def test_a_replayed_command_is_ignored(self) -> None:
        self.air.step()
        self.air.port.write(FORWARD)
        recorded = list(self.air.up)
        self.assertTrue(self.air.pico())
        self.air.now += 0.3
        self.air.up = recorded
        self.assertFalse(self.air.pico())

    def test_a_command_held_up_on_the_way_is_not_acted_on_late(self) -> None:
        self.air.step()
        self.air.port.write(FORWARD)
        self.air.now += wifi_logic.MAX_AGE_MS / 1000 + 0.1
        self.assertFalse(self.air.pico())

    def test_a_stranger_is_ignored(self) -> None:
        self.air.step()
        line = FORWARD.decode().strip()
        good = sign(KEY, f"C boot1 50 {self.air.ms()} {line}")
        for data in (
            sign(bytes(32), f"C boot1 50 {self.air.ms()} {line}"),
            good.replace(b"200", b"900", 1),
            good[:-1],
            FORWARD,
            b"",
            b"\xff" * 200,
        ):
            self.assertEqual(self.air.guard.receive(data, self.air.ms()), (None, None))
        self.assertEqual(self.air.guard.receive(good, self.air.ms()), ("command", line))

    def test_the_pico_restarting_is_noticed_and_driving_resumes(self) -> None:
        self.air.step()
        self.air.step()
        self.air.restart("boot2")
        self.assertFalse(self.air.step())  # Meant for the old start: refused.
        self.assertTrue(self.air.step())

    def test_a_restarted_page_is_not_mistaken_for_a_replay(self) -> None:
        for _ in range(10):
            self.air.step()
        self.air.port = WifiPort(KEY, link=self.air, clock=lambda: self.air.now)
        self.air.down.clear()
        self.air.now += 0.5
        self.assertFalse(self.air.step())
        self.assertTrue(self.air.step())


if __name__ == "__main__":
    unittest.main()
