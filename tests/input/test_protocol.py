import re
from math import radians
from pathlib import Path

import pytest

from f22sim.input import protocol
from f22sim.input.protocol import checksum, format_sample, parse_sample

GOOD = "JOY,1,42,123456,12.50,-3.25,-179.99,4*57"
FIRMWARE = Path(__file__).parents[2] / "firmware" / "joystick" / "joystick.ino"


def with_checksum(body):
    return f"{body}*{checksum(body)}"


def test_reads_a_good_line():
    sample = parse_sample(GOOD, received_s=7.0)
    assert sample.sequence == 42
    assert sample.received_s == 7.0
    assert sample.roll_rad == pytest.approx(radians(12.5))
    assert sample.pitch_rad == pytest.approx(radians(-3.25))
    assert sample.yaw_rad == pytest.approx(radians(-179.99))
    assert sample.flags == 4


def test_writes_the_same_line():
    assert format_sample(42, 123456, 12.5, -3.25, -179.99, 4) == GOOD


@pytest.mark.parametrize("text", [FIRMWARE.read_text(encoding="utf-8"), protocol.__doc__])
def test_the_worked_examples_agree(text):
    examples = re.findall(r"JOY,1,\d+,\S+\*[0-9A-F]{2}", text)
    assert examples == [GOOD]


def test_every_cut_off_line_is_rejected():
    for length in range(len(GOOD)):
        assert parse_sample(GOOD[:length], 0.0) is None


def test_every_single_changed_character_is_rejected():
    for i, old in enumerate(GOOD):
        for new in "0159,.-*AJ x":
            if new != old:
                assert parse_sample(GOOD[:i] + new + GOOD[i + 1 :], 0.0) is None


@pytest.mark.parametrize(
    "body",
    [
        "JOY,2,1,1,0.00,0.00,0.00,0",  # unknown version
        "JOY,1,1,1,0.00,0.00,0",  # a value is missing
        "JOY,1,1,1,0.00,0.00,0.00,0,0",  # a value too many
        "JOY,1,70000,1,0.00,0.00,0.00,0",  # sequence too large
        "JOY,1,1,1,NAN,0.00,0.00,0",
        "JOY,1,1,1,181.00,0.00,0.00,0",
        "JOY,1,1,1,0.00,91.00,0.00,0",
        "JOY,1,1,1,0.00,0.00,359.00,0",
        "ADI,1,1,0.00,0.00,0.00,0",  # the original flight computer
    ],
)
def test_wrong_content_is_rejected_even_with_a_correct_checksum(body):
    assert parse_sample(with_checksum(body), 0.0) is None
