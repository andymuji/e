"""Pico base controller: four BTS7960 motor drivers and four wheel encoders.

Runs at power-up on a Raspberry Pi Pico H or Pico 2 W under MicroPython. Takes wheel
commands from the Pi over USB serial and reports encoder counts back; the
line protocol and every rule about when a wheel may turn are in
base_logic.py, which is tested on a PC. This file only touches pins.

FAIL CLOSED. The motor drivers are enabled only while a fresh, valid command
asks for motion. They are disabled:
  - at power-up and after ANY reset, including a hardware-watchdog reset,
    because the enable pin is the first thing this file drives, and it is
    driven low;
  - when no valid command has arrived for base_logic.COMMAND_TIMEOUT_MS;
  - when a line is garbled, out of range or too long;
  - on any exception, including Ctrl-C;
  - if this loop stops running: the hardware watchdog then resets the Pico
    within WATCHDOG_MS, which lands back at the first point above.

This is the SOFTWARE side of stopping. It is not an emergency stop. The
physical emergency stop must cut the 12 V motor supply itself, upstream of
the BTS7960 boards, and must not depend on this Pico or on the Pi.

WIRING NOTES
  - Pico GPIO is 3.3 V ONLY and not 5 V tolerant. Encoders powered from 5 V
    put 5 V on their A/B outputs: those need a level shifter (or a divider)
    before they reach a Pico pin, or they will damage it. Encoders that run
    from 3.3 V can be wired straight in.
  - Each BTS7960 board's VCC pin goes to the Pico's 3V3 (OUT) pin, pin 36,
    NOT to 5 V: VCC powers the board's input buffer, and at 3.3 V its logic
    levels match the Pico's. All grounds are common: Pico GND, every board's
    GND, and the battery negative.
  - R_EN and L_EN on every board are tied together and to ENABLE_PIN, with
    one 4.7 kOhm resistor from that line to GND. It holds the line low while
    the Pico boots, and if the wire comes loose or the Pico is unplugged. Do
    not rely on the chip's own pull-down, and do not use a bigger resistor:
    early RP2350 chips (Pico 2 W) have a pin leakage fault, erratum E9.
  - Nothing else may drive the BTS7960 inputs. See AGENTS.md: no other
    node, board or remote connects to the motor controller.

WI-FI BENCH MODE. If wifi_config.py is on the Pico (robot/scripts/pico.py
load-wifi puts it there), the Pico makes its own Wi-Fi and takes commands from
there INSTEAD of USB, by the rules in wifi_logic.py. Everything under FAIL
CLOSED still holds. It skips robot_safety, so it is for wheels in the air only;
the Pi's driver cannot drive a Pico in this mode.

SERVICE MODE. Once the hardware watchdog is started it cannot be stopped,
and it resets the Pico whenever this program is interrupted - which is what
it is for, but it also means Thonny or mpremote cannot copy new files over a
running controller. Put a jumper from SERVICE_PIN to GND and power-cycle:
the controller then keeps the motors off, never starts the watchdog, and
drops to the prompt. Remove the jumper and power-cycle to drive again.
"""

from machine import Pin

# ---------------------------------------------------------------------------
# PIN TABLE. The only place a pin number appears. Change pins here and only
# here. GPnn numbers, not the physical pin numbers printed on the board edge.
# ---------------------------------------------------------------------------

# R_EN + L_EN of all four BTS7960 boards, with a 4.7 kOhm pull-down to GND.
# High = drivers allowed to drive. Low = every motor output off.
ENABLE_PIN = 22

# Jumper to GND at power-up for service mode (see above).
SERVICE_PIN = 21

# On-board LED: lit while the motor drivers are enabled. By name, not number:
# on a Pico 2 W it hangs off the wireless chip, and GP25 is not the LED.
LED_PIN = "LED"

# One row per wheel, in protocol order FL, FR, RL, RR.
#   RPWM, LPWM      the BTS7960's two PWM inputs (forward, reverse). Each
#                   pair shares one RP2040 PWM slice (GP0/1 is slice 0, ...).
#   ENC_A, ENC_B    the encoder's two channels. 3.3 V signals only.
#   motor_rev       True if a positive command turns this wheel backwards.
#   encoder_rev     True if this wheel counts down when turning forwards.
# The *_rev flags are PLACEHOLDERS until the wheels are tested on the bench,
# raised off the floor: see README.md.
WHEELS = (
    # name,          RPWM, LPWM, ENC_A, ENC_B, motor_rev, encoder_rev
    ("front_left",   0,    1,    10,    11,    False,     False),
    ("front_right",  2,    3,    12,    13,    False,     False),
    ("rear_left",    4,    5,    14,    15,    False,     False),
    ("rear_right",   6,    7,    16,    17,    False,     False),
)

# GP26, GP27 and GP28 are left free: they are the ADC inputs, and GP26 is
# where a battery-voltage divider would go (see README.md).

PWM_FREQUENCY_HZ = 20_000  # Above hearing; the BTS7960 is rated to 25 kHz.

# Hardware watchdog. If the loop below stops for this long, the Pico resets
# and comes back with the motors off.
WATCHDOG_MS = 300

# ---------------------------------------------------------------------------
# Motors off before anything else happens, including importing the rest.
# ---------------------------------------------------------------------------
_enable = Pin(ENABLE_PIN, Pin.OUT, value=0)

import array  # noqa: E402
import select  # noqa: E402
import sys  # noqa: E402
import time  # noqa: E402

import base_logic  # noqa: E402
import machine  # noqa: E402
from machine import PWM  # noqa: E402

_led = Pin(LED_PIN, Pin.OUT, value=0)
_led_lit = False
_pwms = []
for _row in WHEELS:
    for _pin in (_row[1], _row[2]):
        _pwm = PWM(Pin(_pin, Pin.OUT, value=0))
        _pwm.freq(PWM_FREQUENCY_HZ)
        _pwm.duty_u16(0)
        _pwms.append(_pwm)


def show_led(lit):
    """Only on a change: on a Pico 2 W each write is a talk with the wireless
    chip, too slow to repeat on every pass of the main loop."""
    global _led_lit
    if lit != _led_lit:
        _led_lit = lit
        _led.value(1 if lit else 0)


def motors_off():
    """Disable first, then zero the duties: the order that never glitches."""
    _enable.value(0)
    for pwm in _pwms:
        pwm.duty_u16(0)
    show_led(False)


def apply(enabled, commands):
    if not enabled:
        motors_off()
        return
    for index, row in enumerate(WHEELS):
        command = -commands[index] if row[5] else commands[index]
        forward, reverse = base_logic.duty_pair(command)
        _pwms[2 * index].duty_u16(forward)
        _pwms[2 * index + 1].duty_u16(reverse)
    # Duties first, enable last, so no wheel starts on a stale duty.
    _enable.value(1)
    show_led(True)


# Encoder counts since the last report, added to by the interrupt handlers.
# Small integers only: see base_logic.EncoderTotals.
_counts = array.array("i", [0] * base_logic.WHEEL_COUNT)
_encoder_pins = []


def _make_handler(index, pin_b):
    counts = _counts
    step = base_logic.quadrature_step

    def handler(pin_a):
        counts[index] += step(pin_a.value(), pin_b.value())

    return handler


def start_encoders():
    for index, row in enumerate(WHEELS):
        pin_a = Pin(row[3], Pin.IN, Pin.PULL_UP)
        pin_b = Pin(row[4], Pin.IN, Pin.PULL_UP)
        pin_a.irq(
            trigger=Pin.IRQ_RISING | Pin.IRQ_FALLING,
            handler=_make_handler(index, pin_b),
            hard=True,
        )
        _encoder_pins.append((pin_a, pin_b))


def take_counts():
    """The counts since the last call, read and zeroed with interrupts off."""
    state = machine.disable_irq()
    try:
        deltas = tuple(_counts)
        for index in range(base_logic.WHEEL_COUNT):
            _counts[index] = 0
    finally:
        machine.enable_irq(state)
    return deltas


def send(line):
    sys.stdout.write(line + "\n")


def reset_cause():
    cause = machine.reset_cause()
    if cause == machine.WDT_RESET:
        return "watchdog"
    if cause == machine.PWRON_RESET:
        return "power"
    return f"other-{cause}"


class Radio:
    """The Pico's own Wi-Fi, and the one Mac it answers."""

    def __init__(self, config):
        import binascii
        import network
        import os
        import socket

        import wifi_logic

        access_point = network.WLAN(network.AP_IF)
        access_point.config(ssid=config.SSID, password=config.PASSWORD)
        access_point.active(True)
        start = time.ticks_ms()
        while not access_point.active():
            if base_logic.ticks_diff(time.ticks_ms(), start) > 15000:
                raise RuntimeError("Wi-Fi did not start")
            time.sleep_ms(50)
        # Power saving would add silences long enough to stop the wheels.
        access_point.config(pm=network.WLAN.PM_NONE)
        self.size = wifi_logic.DATAGRAM_MAX + 1  # One over, so too long shows.
        self.guard = wifi_logic.WifiGuard(
            binascii.unhexlify(config.KEY), binascii.hexlify(os.urandom(8)).decode()
        )
        self.socket = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.socket.bind(socket.getaddrinfo("0.0.0.0", wifi_logic.PORT)[0][-1])
        self.socket.setblocking(False)
        self.peer = None

    def commands(self):
        """Command lines that have arrived, a bounded number per pass."""
        lines = []
        for _ in range(16):
            try:
                data, sender = self.socket.recvfrom(self.size)
            except OSError:  # Nothing waiting.
                break
            kind, line = self.guard.receive(data, time.ticks_ms())
            if kind is not None:
                self.peer = sender
            if kind == "command":
                lines.append(line)
        return lines

    def send(self, line):
        if self.peer is None:
            return
        try:
            self.socket.sendto(self.guard.wrap(line), self.peer)
        except OSError:
            pass  # The Mac has gone; the command timeout stops the wheels.


def start_radio():
    try:
        import wifi_config
    except ImportError:
        return None
    return Radio(wifi_config)


def run():
    # Before the hardware watchdog: starting Wi-Fi takes longer than it allows.
    # The motors are off until the loop below runs.
    radio = start_radio()
    watchdog = machine.WDT(timeout=WATCHDOG_MS)
    logic = base_logic.BaseLogic()
    lines = base_logic.LineAssembler()
    totals = base_logic.EncoderTotals([row[6] for row in WHEELS])
    poll = select.poll()
    poll.register(sys.stdin, select.POLLIN)
    start_encoders()

    send(base_logic.format_boot(reset_cause()))
    next_report = time.ticks_ms()

    def take(line):
        refused = logic.on_line(line, time.ticks_ms())
        if refused is not None:
            apply(False, logic.STOPPED)
            error = base_logic.format_error(refused)
            send(error)
            if radio:
                radio.send(error)

    while True:
        watchdog.feed()

        if radio:
            for line in radio.commands():
                take(line)

        # Read what has arrived, but a bounded amount per pass, so a flood
        # of input cannot starve the watchdog or the timeout check below.
        # In Wi-Fi mode USB is not a source of commands: one at a time.
        for _ in range(0 if radio else 128):
            if not poll.poll(0):
                break
            for line in lines.feed(sys.stdin.buffer.read(1)):
                take(line)

        enabled, commands = logic.outputs(time.ticks_ms())
        apply(enabled, commands)

        now = time.ticks_ms()
        if base_logic.ticks_diff(now, next_report) >= 0:
            next_report = time.ticks_add(next_report, base_logic.REPORT_PERIOD_MS)
            if base_logic.ticks_diff(now, next_report) > 0:
                next_report = now  # Fell behind; do not burst to catch up.
            report = base_logic.format_report(now, enabled, totals.absorb(take_counts()))
            send(report)
            if radio:
                radio.send(report)


def main():
    service = Pin(SERVICE_PIN, Pin.IN, Pin.PULL_UP)
    if service.value() == 0:
        motors_off()
        send(base_logic.format_boot("service"))
        return  # To the prompt, motors off, no watchdog.
    try:
        run()
    finally:
        # Every way out of run() - an exception, Ctrl-C - ends here with the
        # motors off. The watchdog then resets the Pico, which starts again
        # with the motors off and waits for a fresh command.
        motors_off()


main()
