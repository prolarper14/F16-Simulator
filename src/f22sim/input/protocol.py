"""The USB message format. Must match firmware/joystick/joystick.ino.

    JOY,1,seq,time_ms,roll_deg,pitch_deg,yaw_deg,flags*CS

Worked example, also written in the firmware; a test checks both copies:

    JOY,1,42,123456,12.50,-3.25,-179.99,4*57
"""

import re

from f22sim.contracts import StickSample
from f22sim.contracts.units import radians

_ANGLE = r"(-?[0-9]{1,3}(?:\.[0-9]+)?)"
_JOY_LINE = re.compile(
    r"JOY,1,([0-9]{1,5}),[0-9]{1,10}," + f"{_ANGLE},{_ANGLE},{_ANGLE}," + r"([0-9]{1,3})"
)


def checksum(text: str) -> str:
    """All characters combined with XOR, as two hexadecimal digits."""
    total = 0
    for byte in text.encode("ascii"):
        total ^= byte
    return f"{total:02X}"


def format_sample(
    sequence: int, time_ms: int, roll_deg: float, pitch_deg: float, yaw_deg: float, flags: int = 0
) -> str:
    """Write a line exactly as the firmware does. Used by the fake joystick."""
    body = f"JOY,1,{sequence},{time_ms},{roll_deg:.2f},{pitch_deg:.2f},{yaw_deg:.2f},{flags}"
    return f"{body}*{checksum(body)}"


def parse_sample(line: str, received_s: float) -> StickSample | None:
    """Return the sample, or None if anything at all is wrong with the line."""
    body, star, received_checksum = line.partition("*")
    match = _JOY_LINE.fullmatch(body)
    if not match or not star or received_checksum != checksum(body):
        return None

    sequence, flags = int(match[1]), int(match[5])
    roll_deg, pitch_deg, yaw_deg = float(match[2]), float(match[3]), float(match[4])
    if sequence > 65535 or flags > 255:
        return None
    if abs(roll_deg) > 180 or abs(pitch_deg) > 90 or abs(yaw_deg) > 180:
        return None
    return StickSample(
        sequence, received_s, radians(roll_deg), radians(pitch_deg), radians(yaw_deg), flags
    )
