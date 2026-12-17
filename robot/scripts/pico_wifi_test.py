"""Run ON THE MAC: does Wi-Fi work on our Pico 2 W, and is it quick enough?

    ~/pico-kit/venv/bin/python ~/e/robot/scripts/pico_wifi_test.py
    ... pico_wifi_test.py --again    # the Wi-Fi build is already on the Pico

Motor battery OFF and disconnected. This REPLACES our motor program with a
Wi-Fi build of MicroPython, and never turns a wheel: the only motor pin it
touches is the enable pin, held low. Put the motor program back with
`pico.py load`.

The Pico makes its own Wi-Fi with a new random password. You join it, and the
Mac sends small messages at the rate wheel commands would go, timing the gaps.
"""

from __future__ import annotations

import secrets
import socket
import subprocess
import sys
import tempfile
import threading
import time

from pico import KIT, copy_to, drive, one_port, wait_for

IMAGE = "pico2w-1.27-clean.uf2"  # v1.29.0 froze on ours; v1.27.0 is untried.
PICO = ("192.168.4.1", 5005)  # The address MicroPython gives its own Wi-Fi.
PERIOD = 0.05  # 20 a second, like wheel commands.
GAP_LIMIT = 0.25  # The motor program stops the wheels after this long.
JOIN_SECONDS = 240
TEST_SECONDS = 60
SSID = "robot-wifi-test"

ON_PICO = """
from machine import Pin
enable = Pin(22, Pin.OUT, value=0)  # Motor drivers off, and nothing turns them on.
import network, socket, time
ap = network.WLAN(network.AP_IF)
ap.config(ssid=%(ssid)r, password=%(password)r)
ap.active(True)
start = time.ticks_ms()
while not ap.active():
    if time.ticks_diff(time.ticks_ms(), start) > 15000:
        raise RuntimeError("Wi-Fi did not start")
    time.sleep_ms(100)
ap.config(pm=network.WLAN.PM_NONE)
s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
s.bind(("0.0.0.0", 5005))
s.setblocking(False)
print("WIFI", ap.ifconfig()[0])
start = beat = time.ticks_ms()
heard = None
while time.ticks_diff(time.ticks_ms(), start) < %(life_ms)d:
    try:
        data, sender = s.recvfrom(64)
        now = time.ticks_ms()
        if heard is not None and time.ticks_diff(now, heard) >= 250:
            print("GAP", time.ticks_diff(now, heard))
        heard = now
        s.sendto(data, sender)
    except OSError:
        time.sleep_ms(1)
    if time.ticks_diff(time.ticks_ms(), beat) >= 1000:
        beat = time.ticks_ms()
        print("ALIVE")
"""


class PicoProgram:
    """The test program on the Pico, and when it was last heard over USB."""

    def __init__(self, port, password):
        self.process = None
        self.output, self.address, self.last_alive = [], None, None
        self.gaps = []  # Silences the Pico itself noticed, in ms.
        source = ON_PICO % {
            "ssid": SSID,
            "password": password,
            "life_ms": (JOIN_SECONDS + TEST_SECONDS + 30) * 1000,
        }
        self.file = tempfile.NamedTemporaryFile("w", suffix=".py")
        self.file.write(source)
        self.file.flush()
        # "resume" skips mpremote's soft reset, which froze the Pico 2 W.
        self.process = subprocess.Popen(
            [sys.executable, "-m", "mpremote", "connect", port, "resume", "run", self.file.name],
            stdout=subprocess.PIPE,
            stderr=subprocess.STDOUT,
            text=True,
        )
        threading.Thread(target=self._listen, daemon=True).start()

    def _listen(self):
        for line in self.process.stdout:
            line = line.strip()
            if line == "ALIVE":
                self.last_alive = time.monotonic()
            elif line.startswith("WIFI "):
                self.address = line[5:]
                self.last_alive = time.monotonic()
            elif line.startswith("GAP "):
                self.gaps.append(int(line[4:]))
            elif line:
                self.output.append(line)

    def check(self):
        if self.process.poll() is not None:
            sys.exit("FAILED: the Pico's test program ended.\n" + "\n".join(self.output[-8:]))
        if self.last_alive and time.monotonic() - self.last_alive > 5:
            sys.exit("FAILED: the Pico froze with Wi-Fi on (silent on USB for 5 seconds).")

    def close(self):
        self.process.terminate()
        self.file.close()


def answered(link, token):
    """One message there and back. The token proves it is our Pico."""
    try:
        link.sendto(token, PICO)
        return link.recvfrom(64)[0] == token
    except OSError:  # Not joined yet, or no answer in time.
        return False


def measure(link, token, seconds, check=lambda: None):
    """Send at the wheel-command rate. Returns (sent, answered, gaps).

    Each gap is (seconds into the test, how long), both ways included.
    """
    start = last = time.monotonic()
    next_send, sent, seen, gaps = start, 0, set(), []
    while True:
        now = time.monotonic()
        if now - start >= seconds:
            return sent, len(seen), [*gaps, (last - start, now - last)]
        if now >= next_send:
            check()
            try:
                link.sendto(token + b" %d" % sent, PICO)
            except OSError:
                pass  # Counts as lost.
            sent += 1
            next_send += PERIOD
        link.settimeout(max(0.001, next_send - time.monotonic()))
        try:
            data = link.recvfrom(64)[0]
        except OSError:
            continue
        if data.startswith(token + b" ") and data not in seen:
            seen.add(data)
            now = time.monotonic()
            gaps.append((last - start, now - last))
            last = now


def install():
    if not (KIT / IMAGE).exists():
        sys.exit(f"PROBLEM: {KIT / IMAGE} is missing.")
    print("This ERASES our motor program from the Pico, for a Wi-Fi test.")
    print("1. Motor battery OFF and disconnected.  2. Unplug the Pico.")
    print("3. HOLD the BOOTSEL button, plug the Pico into this Mac, then let go.")
    print("Waiting...")
    volume = wait_for(drive, 180)
    if not volume:
        sys.exit("PROBLEM: the Pico never appeared. Try again, or try another cable.")
    if volume.name != "RP2350":
        sys.exit("STOPPED: this is an older Pico, not a Pico 2 W. Nothing was changed.")
    print("Installing the Wi-Fi build...")
    copy_to(volume, IMAGE)
    time.sleep(5)  # The first start formats the Pico's storage.


def main():
    if sys.argv[1:] not in ([], ["--again"]):
        sys.exit("The only option is --again.")
    if not sys.argv[1:]:
        install()
    password = "".join(secrets.choice("abcdefghjkmnpqrstuvwxyz23456789") for _ in range(12))
    program = PicoProgram(one_port(), password)
    link = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    try:
        if not wait_for(lambda: program.check() or program.address, 30):
            sys.exit("FAILED: Wi-Fi never started on the Pico.\n" + "\n".join(program.output[-8:]))
        if program.address != PICO[0]:
            sys.exit(f"PROBLEM: unexpected Pico address {program.address}.")
        print("\nWi-Fi is ON. Keep the USB cable in. On this Mac, join this Wi-Fi:")
        print(f"    name: {SSID}\n    password: {password}")
        print("The Mac has no internet while joined. Click Allow if it asks about local devices.")
        token = secrets.token_hex(8).encode()
        link.settimeout(0.5)

        def joined():
            program.check()
            return answered(link, token)

        if not wait_for(joined, JOIN_SECONDS):
            sys.exit(
                "PROBLEM: the Mac never reached the Pico. Was it joined to that Wi-Fi? Also look in\n"
                "System Settings > Privacy & Security > Local Network, and allow Terminal."
            )
        print(f"Connected. Measuring for {TEST_SECONDS} seconds...")
        program.gaps.clear()
        sent, back, gaps = measure(link, token, TEST_SECONDS, program.check)
        longest = max(length for _, length in gaps)
        long_ones = [gap for gap in gaps if gap[1] >= GAP_LIMIT]
        print(f"\n{back} of {sent} messages came back. Longest silence: {longest * 1000:.0f} ms.")
        for at, length in long_ones:
            print(f"  silence of {length * 1000:.0f} ms, {at:.0f} s into the test")
        print(f"The Pico itself noticed these silences (ms): {program.gaps or 'none'}")
        # Commands only travel Mac to Pico, so the Pico's own count decides.
        if gaps[-1][1] >= GAP_LIMIT:
            print("LOST: the connection had dropped when the test ended.")
        elif not program.gaps:
            print("PASS: commands reached the Pico often enough to keep the wheels turning.")
        else:
            print(f"CUTS OUT: the wheels would have stopped {len(program.gaps)} time(s) in {TEST_SECONDS} s.")
    finally:
        program.close()
        link.close()
        print("You can rejoin your own Wi-Fi. To put the motor program back: pico.py load")


if __name__ == "__main__":
    try:
        main()
    except KeyboardInterrupt:
        sys.exit("\nCancelled.")
    except OSError as error:
        sys.exit(f"PROBLEM: lost the Pico ({error}). Unplug it, plug it back in, try again.")
