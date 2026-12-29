from math import hypot

import pytest

from f22sim.contracts.rotations import euler_from_quaternion
from f22sim.render.scripted_flight import SCRIPT, ScriptedFlight

WHOLE_FLIGHT_S = sum(leg.duration_s for leg in SCRIPT)


@pytest.fixture(scope="module")
def samples():
    flight = ScriptedFlight()
    return [flight.advance(0.05) for _ in range(int(WHOLE_FLIGHT_S / 0.05))]


def test_it_includes_every_manoeuvre():
    names = " ".join(leg.name for leg in SCRIPT)
    for manoeuvre in ("level flight", "climb", "banked turn", "roll", "loop"):
        assert manoeuvre in names


def test_it_never_touches_the_ground_and_ends_at_its_starting_height(samples):
    heights = [s.altitude_m for s in samples]
    assert min(heights) > 100
    assert max(heights) > 2500  # above the clouds
    assert heights[-1] == pytest.approx(heights[0], abs=5)


def test_motion_is_smooth_even_through_the_loop(samples):
    for a, b in zip(samples, samples[1:], strict=False):
        moved = hypot(*(q - p for p, q in zip(a.state.position_ned_m, b.state.position_ned_m,
                                              strict=True)))  # fmt: skip
        assert moved == pytest.approx(a.airspeed_mps * 0.05, rel=0.02)


def test_it_goes_upside_down(samples):
    rolls = [abs(euler_from_quaternion(s.state.attitude)[0]) for s in samples]
    assert max(rolls) > 3.0


def test_every_control_moves(samples):
    for name in ("tail_symmetric_rad", "tail_differential_rad", "aileron_rad", "flaperon_rad",
                 "rudder_rad", "nozzle_pitch_rad"):  # fmt: skip
        values = [getattr(s.state.controls, name) for s in samples]
        assert max(values) - min(values) > 0.05, name


def test_the_path_is_the_same_at_any_frame_rate():
    slow, fast = ScriptedFlight(), ScriptedFlight()
    for _ in range(30 * 20):
        a = slow.advance(1 / 30)
    for _ in range(144 * 20):
        b = fast.advance(1 / 144)
    assert a.state.position_ned_m == pytest.approx(b.state.position_ned_m, abs=0.1)
