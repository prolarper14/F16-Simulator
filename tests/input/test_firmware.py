"""Runs the real joystick.ino on the PC with a simulated sensor (see firmware_sim).

This checks its calculations, signs and fault handling. It cannot check wiring,
sensor noise, or whether the Uno is fast enough. Skipped without a C++ compiler.
"""

import re
import shutil
import subprocess
from math import degrees
from pathlib import Path

import pytest

from f22sim.contracts import STICK_FLAG_COMPASS, STICK_FLAG_IMU
from f22sim.input.protocol import parse_sample

COMPILER = shutil.which("g++")
SIMULATION = Path(__file__).parent / "firmware_sim"
SKETCH = Path(__file__).parents[2] / "firmware" / "joystick" / "joystick.ino"
NEVER = 99.0

pytestmark = pytest.mark.skipif(COMPILER is None, reason="needs the g++ compiler")


def as_cpp(sketch: str) -> str:
    """Declare every function first, which the Arduino IDE does automatically."""
    functions = list(re.finditer(r"^\w[^\n;]*\([^;{]*\)(?=\n\{)", sketch, re.MULTILINE))
    declarations = "".join(match[0] + ";\n" for match in functions)
    first = functions[0].start()
    return sketch[:first] + declarations + sketch[first:]


@pytest.fixture(scope="module")
def program(tmp_path_factory):
    folder = tmp_path_factory.mktemp("firmware")
    (folder / "sketch.cpp").write_text(as_cpp(SKETCH.read_text(encoding="utf-8")))
    program = folder / "simulation.exe"
    subprocess.run(
        [COMPILER, "-std=gnu++17", "-static", f"-I{SIMULATION}", f"-I{folder}"]
        + ["-o", program, SIMULATION / "simulation.cpp"],
        check=True,
    )
    return program


def fly(program, unplug=NEVER, replug=NEVER, glitch=NEVER, fail_first=0, fail_count=0, compass=1):
    """Return (time in s, sample) for every message, and the other lines."""
    settings = [unplug, replug, glitch, fail_first, fail_count, compass]
    result = subprocess.run(
        [program, *map(str, settings)], capture_output=True, text=True, check=True, timeout=30
    )
    samples, others = [], []
    for line in result.stdout.splitlines():
        if not line.startswith("JOY"):
            if line:
                others.append(line)
            continue
        sample = parse_sample(line, 0.0)
        assert sample is not None, line
        samples.append((int(line.split(",")[3]) / 1000, sample))
    return samples, others


def largest_error_deg(samples):
    """Compare roll and pitch with the true motion described in simulation.cpp."""
    errors = [0.0]
    for time_s, sample in samples:
        if sample.flags & STICK_FLAG_IMU:
            continue
        tilt = min(max(time_s - 4, 0), 1) - min(max(time_s - 9, 0), 1)
        errors.append(abs(degrees(sample.roll_rad) - 30 * tilt))
        errors.append(abs(degrees(sample.pitch_rad) - 10 * tilt))
    return max(errors)


def largest_heading_error_deg(samples):
    """The stick always faces east. Skip messages that say the heading is unusable."""
    return max(abs(degrees(s.yaw_rad) - 90) for _, s in samples if s.flags == 0)


def faults(samples):
    return [time_s for time_s, sample in samples if sample.flags & STICK_FLAG_IMU]


def test_angles_signs_and_rate(program):
    samples, others = fly(program)
    assert others[-1] == "INFO,Calibrating: keep the stick still"
    assert largest_error_deg(samples) < 1
    assert largest_heading_error_deg(samples) < 2
    assert not any(sample.flags for _, sample in samples)
    seconds = samples[-1][0] - samples[0][0]
    assert len(samples) / seconds == pytest.approx(100, abs=2)


def test_a_missing_compass_is_only_a_flag(program):
    samples, _ = fly(program, compass=0)
    assert all(sample.flags == STICK_FLAG_COMPASS for _, sample in samples)
    assert largest_error_deg(samples) < 1


@pytest.mark.parametrize("fail_count", [0, 1, 3, 40])
@pytest.mark.parametrize("fail_first", range(7))  # 6 settings, then starting the compass
def test_recovers_after_unplugging_whichever_setting_fails(program, fail_first, fail_count):
    samples, _ = fly(program, 6.0, 7.0, NEVER, fail_first, fail_count)
    assert min(faults(samples)) < 6.02
    assert 7.15 < max(faults(samples)) < 7.8
    assert largest_error_deg(samples) < 1
    assert largest_heading_error_deg(samples) < 2
    # A compass that never starts again must not stop roll and pitch.
    compass_is_dead = fail_first == 6 and fail_count == 40
    assert samples[-1][1].flags == (STICK_FLAG_COMPASS if compass_is_dead else 0)


@pytest.mark.parametrize("fail_first", range(7))
def test_a_glitch_that_fails_no_reading_is_found_within_a_second(program, fail_first):
    samples, _ = fly(program, glitch=7.0, fail_first=fail_first, fail_count=2)
    assert 7.0 < min(faults(samples)) < 8.05
    assert max(faults(samples)) < 8.4
    assert largest_error_deg([(t, s) for t, s in samples if not 7 <= t <= 8.05]) < 1
    assert not samples[-1][1].flags


def test_losing_power_while_calibrating_is_an_error(program):
    samples, others = fly(program, glitch=1.5)
    assert samples == []
    assert others[-1].startswith("ERROR,")
