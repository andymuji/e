"""Run ON THE MAC, with the Pico plugged into the Mac and the motor battery off.

    ~/pico-kit/venv/bin/python ~/e/robot/scripts/pico.py check   # only listens
    ~/pico-kit/venv/bin/python ~/e/robot/scripts/pico.py load    # wipe and load
    ~/pico-kit/venv/bin/python ~/e/robot/scripts/pico.py load-wifi

load-wifi puts on the same program plus this Pico's own Wi-Fi, for
wheel_test_site --wifi with the wheels in the air. `load` goes back to USB,
which the Pi needs.

Needs no internet: ~/pico-kit holds MicroPython, the wiper and mpremote.
"""

from __future__ import annotations

import glob
import json
import os
from pathlib import Path
import secrets
import subprocess
import sys
import tempfile
import time

REPO = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(REPO / "robot/ros2_ws/src/robot_base"))

from robot_base.protocol import EncoderReport, parse_pico_line  # noqa: E402
from robot_base.wifi_port import SETTINGS  # noqa: E402

KIT = Path.home() / "pico-kit"
FIRMWARE = REPO / "robot/firmware/pico_base"
WIFI_IMAGE = "pico2w-1.27-clean.uf2"  # v1.29.0 froze on ours; this did not.
OLD, NEW = Path("/Volumes/RPI-RP2"), Path("/Volumes/RP2350")


def wait_for(what, seconds):
    end = time.monotonic() + seconds
    while time.monotonic() < end:
        found = what()
        if found:
            return found
        time.sleep(0.3)
    return None


def ports():
    return glob.glob("/dev/cu.usbmodem*")


def drive():
    return next((path for path in (OLD, NEW) if (path / "INFO_UF2.TXT").exists()), None)


def one_port():
    found = wait_for(ports, 15)
    if not found:
        sys.exit("PROBLEM: no Pico found. Use a DATA cable, and click Allow if the Mac asks.")
    if len(found) > 1:
        sys.exit("PROBLEM: more than one USB device found. Unplug everything but the Pico.")
    return found[0]


def reports(port, seconds=4):
    """How many of our controller's reports arrive. Sends nothing."""
    import serial

    count, pending = 0, b""
    with serial.Serial(port, 115200, timeout=0.2) as link:
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            pending += link.read(256)
            *lines, pending = pending.split(b"\n")
            for line in lines:
                try:
                    count += isinstance(
                        parse_pico_line(line.decode(errors="replace")), EncoderReport
                    )
                except ValueError:
                    pass
    return count


def check():
    if drive():
        sys.exit("NOT LOADED: the Pico is in loading mode. Run load.")
    if reports(one_port()) < 3:
        sys.exit("NOT LOADED: a Pico is there, but our code is not running. Run load.")
    print("ALL GOOD: our code is running on the Pico.")


def copy_to(volume, name):
    # The Pico restarts as the copy ends, so cp may report a harmless error.
    subprocess.run(
        ["cp", "-X", str(KIT / name), str(volume) + "/"], stderr=subprocess.DEVNULL
    )
    if not wait_for(lambda: not volume.exists(), 60):
        sys.exit("PROBLEM: the copy did not finish. If the Mac asked for access, click Allow. Try again.")


def wifi_settings():
    """This robot's Wi-Fi name, password and signing key, made once and kept.

    They stay in ~/pico-kit, readable by this user only, and out of git.
    """
    if not SETTINGS.exists():
        letters = "abcdefghjkmnpqrstuvwxyz23456789"
        made = {
            "ssid": "robot-wheels",
            "password": "".join(secrets.choice(letters) for _ in range(12)),
            "key": secrets.token_hex(32),
        }
        handle = os.open(SETTINGS, os.O_WRONLY | os.O_CREAT | os.O_EXCL, 0o600)
        with os.fdopen(handle, "w") as file:
            json.dump(made, file)
    return json.loads(SETTINGS.read_text())


def load(wifi=False):
    if wifi and not (KIT / WIFI_IMAGE).exists():
        sys.exit(f"PROBLEM: {KIT / WIFI_IMAGE} is missing.")
    if subprocess.run(["pgrep", "-qi", "thonny"]).returncode == 0:
        sys.exit("PROBLEM: Thonny is open. Press Cmd-Q in Thonny, then run load again.")
    print("This ERASES the Pico and puts our code on it.")
    print("1. Motor battery OFF.  2. Unplug the Pico.")
    print("3. HOLD the BOOTSEL button, plug the Pico into this Mac, then let go.")
    print("Waiting...")
    volume = wait_for(drive, 180)
    if not volume:
        sys.exit("PROBLEM: the Pico never appeared. Try again, or try another cable.")
    if wifi and volume != NEW:
        sys.exit("STOPPED: this is an older Pico, not a Pico 2 W. Nothing was changed.")
    # Without Wi-Fi: the plain Pico 2 build, even on a Pico 2 W: the W build (v1.29.0) froze on
    # ours, and nothing here uses its wireless. The only loss is the LED.
    # A Pico 2 needs no separate wipe: pico2-clean.uf2 is MicroPython followed
    # by blank flash up to 2 MB, which covers the start of the old files.
    if volume == OLD:
        # MicroPython alone leaves an old main.py, whose watchdog would cut
        # off the copy below.
        print("Found it. Erasing...")
        copy_to(OLD, "wipe.uf2")
        if not wait_for(drive, 60):
            sys.exit("PROBLEM: it did not come back. Unplug it and run load again.")
        time.sleep(1)
    print("Installing MicroPython...")
    if wifi:
        copy_to(volume, WIFI_IMAGE)
    else:
        copy_to(volume, "pico.uf2" if volume == OLD else "pico2-clean.uf2")
    time.sleep(4)  # The first start formats the Pico's storage.
    print("Copying our code...")
    with tempfile.TemporaryDirectory() as folder:
        files = [FIRMWARE / "base_logic.py", FIRMWARE / "main.py"]
        if wifi:
            settings = wifi_settings()
            config = Path(folder) / "wifi_config.py"
            config.write_text(
                "".join(
                    f"{name.upper()} = {settings[name]!r}\n"
                    for name in ("ssid", "password", "key")
                )
            )
            files = [FIRMWARE / "wifi_logic.py", config, *files]  # main.py last.
        copy_code(files)
    time.sleep(8 if wifi else 4)  # Wi-Fi takes a few seconds to start.
    check()
    if wifi:
        print(f"Wi-Fi name: {settings['ssid']}\nPassword:   {settings['password']}")


def copy_code(files):
    # "resume" skips mpremote's soft reset, which froze the Pico 2 W.
    for _ in range(6):
        port = one_port()
        result = subprocess.run(
            [sys.executable, "-m", "mpremote", "connect", port, "resume", "fs", "cp",
             *map(str, files), ":", "+", "reset"],
            capture_output=True,
            text=True,
        )
        if result.returncode == 0:
            return
        print(f"  not yet ({(result.stderr or result.stdout).strip()[-150:]})")
        time.sleep(2)
    users = subprocess.run(["lsof", port], capture_output=True, text=True).stdout
    sys.exit(f"PROBLEM: the copy failed. Using the port: {users or 'nothing'}")


if __name__ == "__main__":
    if sys.argv[1:] not in (["check"], ["load"], ["load-wifi"]):
        sys.exit("Say check, load or load-wifi.")
    try:
        {"check": check, "load": load, "load-wifi": lambda: load(wifi=True)}[sys.argv[1]]()
    except KeyboardInterrupt:
        sys.exit("\nCancelled.")
    except OSError as error:
        sys.exit(f"PROBLEM: lost the Pico ({error}). Unplug it, plug it back in, try again.")
