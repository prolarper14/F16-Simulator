"""Shows live joystick data in the terminal. Press Ctrl+C to stop.

With the real stick:     uv run python tools/stick_monitor.py
Without hardware:        uv run python tools/stick_monitor.py --fake

Uses the port, dead zone and other settings from config/controls.toml.
Close the simulator and the Arduino Serial Monitor first: only one program can use the port.
"""

import argparse
import sys
import time
from functools import partial
from math import degrees
from pathlib import Path

from fake_joystick import FakeJoystick

from f22sim.config import load_control_settings
from f22sim.contracts import ConfigError, KeyState, PilotCommand
from f22sim.input.pilot import PilotInput
from f22sim.input.ports import open_joystick
from f22sim.input.reader import StickReader
from f22sim.input.receiver import LinkState

_CONFIG_DIR = Path(__file__).resolve().parents[1] / "config"
_REFRESH_S = 0.1
_RATE_PERIOD_S = 1.0

# At most 79 characters wide: a row that wraps could not be updated in place.
_WIDTH = 79
_HEADINGS = """\
                 stick angle, deg    |       command      |
status           roll  pitch    yaw  |  roll pitch   yaw  | msg/s  rejected"""


def format_row(link: LinkState, command: PilotCommand, messages_per_s: float) -> str:
    if link.sample is None:
        angles = f"{'-':>6} {'-':>6} {'-':>6}"
    else:
        sample = link.sample
        angles = " ".join(
            f"{degrees(angle):+6.1f}"
            for angle in (sample.roll_rad, sample.pitch_rad, sample.yaw_rad)
        )
    commands = f"{command.roll:+5.2f} {command.pitch:+5.2f} {command.yaw:+5.2f}"
    return (
        f"{command.stick_status.value:13}  {angles}  | {commands}  "
        f"| {messages_per_s:5.0f}  {link.rejected:8}"
    )


def monitor(reader: StickReader, pilot: PilotInput, seconds: float | None) -> None:
    print(_HEADINGS)
    started_s = previous_s = rate_started_s = time.perf_counter()
    accepted_before = 0
    messages_per_s = 0.0
    port = message = ""
    while seconds is None or previous_s - started_s < seconds:
        now_s = time.perf_counter()
        command = pilot.update(KeyState(), now_s, now_s - previous_s)
        previous_s = now_s
        link = reader.state
        if now_s - rate_started_s >= _RATE_PERIOD_S:
            messages_per_s = (link.accepted - accepted_before) / (now_s - rate_started_s)
            accepted_before, rate_started_s = link.accepted, now_s
        if link.port != port:
            port = link.port
            if port:
                print(f"\r{'Connected to ' + port:<{_WIDTH}}")
        if link.message and link.message != message:
            message = link.message
            print(f"\r{message:<{_WIDTH}}")
        # "\r" goes back to the start of the line, so the row updates in place.
        print("\r" + format_row(link, command, messages_per_s), end="", flush=True)
        time.sleep(_REFRESH_S)


def main() -> int:
    parser = argparse.ArgumentParser(description="Show live joystick data")
    parser.add_argument("--fake", action="store_true", help="use a simulated stick")
    parser.add_argument("--port", help='for example COM3; normally taken from "controls.toml"')
    parser.add_argument("--seconds", type=float, help="stop after this long")
    options = parser.parse_args()

    try:
        settings = load_control_settings(_CONFIG_DIR)
    except ConfigError as error:
        print(f"Settings problem: {error}", file=sys.stderr)
        return 2

    if options.fake:
        port = "fake joystick"
        open_connection = FakeJoystick(damage_every=100).open
    else:
        port = options.port or settings.joystick.port
        open_connection = partial(open_joystick, port, settings.joystick.baud)

    print(f"Trying port: {port}")  # if it fails, the reason follows
    reader = StickReader(open_connection)
    pilot = PilotInput(settings, reader)
    reader.start()
    try:
        monitor(reader, pilot, options.seconds)
    except KeyboardInterrupt:
        pass
    finally:
        pilot.close()
        print()
    return 0


if __name__ == "__main__":
    sys.exit(main())
