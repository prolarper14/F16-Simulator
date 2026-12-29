"""The F-16A's aerodynamics against figures printed by NASA, and general good behaviour.

"Coefficients" here are worked out from the forces the model returns, so the whole build-up
is tested, not just the tables.
"""

import random
import shutil
import tomllib
from dataclasses import replace
from math import cos, degrees, isfinite, radians, sin
from pathlib import Path

import pytest

from f22sim.physics.aerodynamics import Surfaces
from f22sim.physics.aircraft_data import load_aircraft
from f22sim.physics.tables import load_csv
from f22sim.physics.tunnel_aerodynamics import forces_and_moments

FOLDER = Path(__file__).parents[2] / "config" / "aircraft" / "f16"
AERO = load_aircraft(FOLDER).aero
NASA = tomllib.loads(
    (Path(__file__).parent / "nasa_tp1538_tables.toml").read_text(encoding="utf-8")
)
FLAP_DOWN = 25.0
DENSITY = 1.2


def coefficients(
    alpha=0.0, beta=0.0, mach=0.1, rates=(0.0, 0.0, 0.0), aero=AERO, speed=60.0, **angles
):
    """(CX, CY, CZ, Cl, Cm, Cn). Angles in degrees with contract signs."""
    surfaces = Surfaces(**{name: radians(angle) for name, angle in angles.items()})
    (x, y, z), (roll, pitch, yaw) = forces_and_moments(
        aero, DENSITY, speed, mach, radians(alpha), radians(beta), rates, surfaces
    )
    push = 0.5 * DENSITY * speed**2 * aero.wing_area_m2
    span, chord = push * aero.span_m, push * aero.chord_m
    return x / push, y / push, z / push, roll / span, pitch / chord, yaw / span


def aero_with(tmp_path, switch):
    """The F-16A with one switch of aircraft.toml at 0."""
    folder = shutil.copytree(FOLDER, tmp_path / switch)
    file = folder / "aircraft.toml"
    text = file.read_text(encoding="utf-8")
    old = f"{switch} = {{ value = 1.0"
    assert old in text
    file.write_text(text.replace(old, old.replace("1.0", "0.0")), encoding="utf-8")
    return load_aircraft(folder).aero


def lift_and_drag(alpha, **more):
    x, _, z, *_ = coefficients(alpha, **more)
    a = radians(alpha)
    return -z * cos(a) + x * sin(a), -x * cos(a) - z * sin(a)


def scheduled_flap(alpha, mach):
    return min(25.0, max(0.0, 1.38 * alpha - 9.05 * 0.7 * mach**2 + 1.45))


# --- NASA's figures ---


@pytest.mark.parametrize(("tail", "row"), [(0, "tail_0"), (-25, "tail_25"), (25, "tail_minus_25")])
def test_pitching_moment_matches_figure_10(tail, row):
    figure = NASA["figure_10"]
    for alpha, expected in zip(figure["alpha_deg"], figure[row], strict=True):
        cm = coefficients(alpha, tail=tail, leading_edge_flap=FLAP_DOWN)[4]
        assert cm == pytest.approx(expected, abs=0.016), f"alpha {alpha}"


def test_lift_matches_figure_9():
    figure = NASA["figure_9"]
    for alpha, expected in zip(figure["alpha_deg"], figure["lift"], strict=True):
        lift, _ = lift_and_drag(alpha, leading_edge_flap=FLAP_DOWN)
        assert lift == pytest.approx(expected, abs=0.02), f"alpha {alpha}"


def test_deep_stall_is_where_nasa_found_it():
    """With the tail fully nose-down the aircraft still balances, stably, near 60 degrees."""

    def cm(alpha, tail):
        return coefficients(alpha, tail=tail, leading_edge_flap=FLAP_DOWN)[4]

    assert cm(55, -25) > 0 > cm(61, -25)
    assert cm(30, -25) < 0  # below about 45 degrees the tail does push the nose down
    assert cm(65, 25) > 0 > cm(67, 25)  # full nose-up balances near 66


FIGURE_47_ALPHAS = (0, 5, 10, 15, 20, 25, 30, 35, 40, 45, 50, 55, 60, 70)


def cm_in_figure_47(alpha, brake, aero=AERO):
    angles = dict(tail=-25, leading_edge_flap=FLAP_DOWN, speed_brake=brake)
    return coefficients(alpha, aero=aero, **angles)[4]


def test_speed_brake_matches_figure_47():
    """NASA TP-1538 figure 47: tail fully nose-down, flap down, brake open. Read by eye."""
    figure = (-0.248, -0.244, -0.245, -0.175, -0.148, -0.136, -0.090)
    figure += (-0.064, -0.064, -0.023, -0.009, 0.005, -0.043, -0.144)
    for alpha, expected in zip(FIGURE_47_ALPHAS, figure, strict=True):
        assert cm_in_figure_47(alpha, 60) == pytest.approx(expected, abs=0.005), f"alpha {alpha}"
    # "results in about -0.025", and it does not "clearly eliminate the trim point" (page 27).
    for alpha in (55, 57.5, 60):
        change = cm_in_figure_47(alpha, 60) - cm_in_figure_47(alpha, 0)
        assert change == pytest.approx(-0.028, abs=0.006)
    assert cm_in_figure_47(55, 60) > 0 > cm_in_figure_47(60, 60)


def test_nasas_speed_brake_table_is_really_brake_and_flaps_together(tmp_path):
    """It gives the lowest curve of figure 47, which also has the trailing-edge flaps down 20
    degrees and the leading-edge flap up. So it must not be used for the brake alone."""
    aero = aero_with(tmp_path, "speed_brake_fraction")
    figure = (-0.226, -0.196, -0.203, -0.151, -0.143, -0.145, -0.122)
    figure += (-0.116, -0.112, -0.091, -0.054, -0.031, -0.060, -0.172)
    for alpha, expected in zip(FIGURE_47_ALPHAS, figure, strict=True):
        cm = cm_in_figure_47(alpha, 60, aero)
        assert cm == pytest.approx(expected, abs=0.004), f"alpha {alpha}"


def test_exact_nasa_numbers_at_a_table_point():
    """Alpha 20, sideslip 10, everything neutral: straight from the files plus the small terms."""
    row, column = 8, 14

    def entry(name):
        return load_csv(FOLDER / "aero" / f"{name}.csv").rows[row][column]

    x, y, z, roll, pitch, yaw = coefficients(20, 10, leading_edge_flap=FLAP_DOWN)
    assert (x, y, z) == pytest.approx((entry("cx_tail_0"), entry("cy"), entry("cz_tail_0")))
    assert pitch == pytest.approx(entry("cm_tail_0") + 0.04)
    assert roll == pytest.approx(entry("cl_tail_0") + 0.0005 * 10)
    assert yaw == pytest.approx(entry("cn_tail_0"))
    up = coefficients(20, 10)
    assert up[1] == pytest.approx(entry("cy_flap_up"))
    assert up[4] == pytest.approx(entry("cm_flap_up") + 0.04)
    turned = coefficients(20, 10, leading_edge_flap=FLAP_DOWN, aileron=-20, rudder=-30)
    assert turned[1] == pytest.approx(entry("cy_aileron") + entry("cy_rudder") - entry("cy"))


# --- Directions and symmetry ---


@pytest.mark.parametrize("mach", [0.1, 0.6, 0.95, 1.6])
@pytest.mark.parametrize("alpha", [0, 5, 12, 20])
def test_positive_deflection_gives_positive_moment(alpha, mach):
    still = coefficients(alpha, mach=mach)
    for control, axis in (("aileron", 3), ("tail", 4), ("rudder", 5)):
        assert coefficients(alpha, mach=mach, **{control: 5})[axis] > still[axis] + 1e-4
        assert coefficients(alpha, mach=mach, **{control: -5})[axis] < still[axis] - 1e-4


def test_speed_brake_slows_and_flap_raises_lift_at_high_alpha():
    assert coefficients(5, speed_brake=60)[0] < coefficients(5)[0] - 0.028
    assert lift_and_drag(5, speed_brake=60)[1] > 1.6 * lift_and_drag(5)[1]
    assert lift_and_drag(30, leading_edge_flap=25)[0] > lift_and_drag(30)[0] + 0.1


@pytest.mark.parametrize("alpha", [-20, -10, 0, 10, 20, 25])
@pytest.mark.parametrize("mach", [0.1, 0.9, 1.5])
def test_straight_flight_has_no_sideways_push(alpha, mach):
    _, side, _, roll, _, yaw = coefficients(alpha, mach=mach, tail=7, leading_edge_flap=9)
    assert (side, roll, yaw) == pytest.approx((0.0, 0.0, 0.0), abs=1e-12)


@pytest.mark.parametrize("mach", [0.1, 0.9])
def test_sideways_push_at_high_alpha_matches_figure_45(mach):
    """NASA TP-1538 figure 45, read by eye. The nose is pushed to the left."""
    figure = {  # alpha: CY, Cl, Cn
        35: (-0.029, -0.007, -0.007),
        40: (-0.084, -0.004, -0.0145),
        45: (-0.024, -0.001, -0.006),
        50: (-0.018, -0.0005, -0.0095),
        55: (-0.030, 0.008, -0.0195),
        60: (-0.042, -0.003, -0.019),
        70: (-0.028, 0.0005, -0.004),
        80: (0.003, 0.003, -0.0025),
        90: (0.0, 0.0, -0.003),
    }
    for alpha, expected in figure.items():
        _, side, _, roll, _, yaw = coefficients(alpha, mach=mach, leading_edge_flap=FLAP_DOWN)
        assert side == pytest.approx(expected[0], abs=0.003), alpha
        assert (roll, yaw) == pytest.approx(expected[1:], abs=0.0012), alpha


@pytest.mark.parametrize("mach", [0.1, 0.9, 1.5])
@pytest.mark.parametrize("tail", [0, 7, -25])
def test_sideways_push_is_the_same_at_every_speed_and_can_be_switched_off(tmp_path, mach, tail):
    without = aero_with(tmp_path, "asymmetry_fraction")
    for alpha in range(26, 91, 4):
        case = dict(mach=mach, tail=tail, leading_edge_flap=9)
        _, side, _, roll, _, yaw = coefficients(alpha, aero=without, **case)
        assert (side, roll, yaw) == pytest.approx((0.0, 0.0, 0.0), abs=1e-12)
        now = coefficients(alpha, **case)
        slow = coefficients(alpha, leading_edge_flap=9)
        assert (now[1], now[3], now[5]) == pytest.approx((slow[1], slow[3], slow[5]), abs=1e-12)
        assert now[1] != 0.0


def test_left_and_right_nearly_mirror_each_other():
    """Measured left and right differ a little. This records how much, up to alpha 30."""
    largest = [0.0] * 6
    for alpha in range(0, 31, 5):
        for beta in (4, 8, 15, 25):
            right = coefficients(alpha, beta, leading_edge_flap=FLAP_DOWN)
            left = coefficients(alpha, -beta, leading_edge_flap=FLAP_DOWN)
            for axis, mirror in enumerate((1, -1, 1, -1, 1, -1)):
                gap = abs(right[axis] - mirror * left[axis])
                largest[axis] = max(largest[axis], gap)
    limits = (0.012, 0.08, 0.09, 0.02, 0.025, 0.01)
    assert all(gap < limit for gap, limit in zip(largest, limits, strict=True)), largest


def test_rotation_is_damped():
    for alpha in range(0, 26, 5):
        still = coefficients(alpha, leading_edge_flap=20)
        for axis in range(3):
            rates = tuple(0.5 if i == axis else 0.0 for i in range(3))
            assert (
                coefficients(alpha, rates=rates, leading_edge_flap=20)[3 + axis] < (still[3 + axis])
            )


# --- Fast flight ---


def test_mach_effects_do_nothing_in_slow_flight():
    off = replace(AERO.mach_effects, mach=type(AERO.mach_effects.mach)([98.0, 99.0]))
    plain = replace(AERO, mach_effects=off)
    angles = dict(tail=3, aileron=4, rudder=-5, leading_edge_flap=6, speed_brake=7)
    for alpha in (-10, 3, 22, 70):
        slow = coefficients(alpha, 5, mach=0.2, **angles)
        assert slow == coefficients(alpha, 5, mach=0.2, aero=plain, **angles)
        assert slow != coefficients(alpha, 5, mach=0.5, **angles)


def test_each_mach_effect_can_be_switched_off(tmp_path):
    def changed(setting):
        aero = aero_with(tmp_path, f"{setting}_fraction")
        case = dict(alpha=4, beta=3, mach=1.8, rates=(0.5, 0.2, 0.3), tail=5, aileron=5, rudder=5)
        now = coefficients(**case)
        without = coefficients(aero=aero, **case)
        gaps = zip("x y z l m n".split(), now, without, strict=True)
        return {name for name, a, b in gaps if abs(a - b) > 1e-6}

    assert changed("lift") == {"z", "m"}
    assert changed("drag") == {"x"}
    assert changed("lift_centre") == {"m"}
    assert changed("sideslip") == {"y", "l", "n"}
    assert changed("damping") == {"l", "m", "n"}
    assert changed("controls") == {"x", "y", "z", "l", "m", "n"}


@pytest.mark.parametrize("mach", [0.1, 0.44, 0.82, 0.9, 1.2, 1.6, 2.2])
@pytest.mark.parametrize("alpha", [-5, 0, 3, 10, 20])
def test_speed_brake_gives_drag_and_no_lift(alpha, mach):
    """Tests of other fighters, for the size: +0.02 with belly brakes alone (TM X-188), and
    +0.05 at Mach 1.6 with a belly brake at 50 degrees (TN D-4773)."""
    opened = lift_and_drag(alpha, mach=mach, speed_brake=60)
    closed = lift_and_drag(alpha, mach=mach)
    assert opened[0] == pytest.approx(closed[0], abs=1e-12)
    # The plates open equally up and down; the F-14's did not turn the nose (TM-83250).
    cm = [coefficients(alpha, mach=mach, speed_brake=angle)[4] for angle in (0, 60)]
    assert cm[0] == pytest.approx(cm[1], abs=1e-12)
    # Four plates of 14.1 square feet together, seen from the front, times NACA RM L57J23a,
    # times 0.63 for slowed air. NASA's recovery setting leaves at most 0.039 at low speed.
    plate_drag = {0.1: 1.17, 0.44: 1.209, 0.82: 1.352, 0.9: 1.42, 1.2: 1.615}.get(mach, 1.61)
    expected = 14.1 * sin(radians(60)) / 300 * plate_drag * 0.63
    assert 0.029 < expected < 0.042
    assert opened[1] - closed[1] == pytest.approx(expected, abs=1e-6)


# Lift, then drag, of the YF-16 with the tail at 0, measured in flight (see mach_cx.csv).
POLARS = {
    0.9: [(0.0, 0.0183), (0.2, 0.0217), (0.4, 0.0358), (0.6, 0.0618)],
    1.2: [(0.0, 0.0440), (0.2, 0.0495), (0.4, 0.0680)],
    1.6: [(0.0, 0.0460), (0.2, 0.0538), (0.4, 0.0820)],
}


@pytest.mark.parametrize("mach", POLARS)
def test_drag_matches_flight_measurements(mach):
    points = [
        lift_and_drag(a / 10, mach=mach, leading_edge_flap=scheduled_flap(a / 10, mach))
        for a in range(-10, 80)
    ]
    for lift, expected in POLARS[mach]:
        _, drag = min(points, key=lambda point: abs(point[0] - lift))
        assert drag == pytest.approx(expected, rel=0.08), f"lift {lift}"


def test_drag_rises_sharply_near_the_speed_of_sound():
    slow, before, after = (lift_and_drag(1, mach=mach)[1] for mach in (0.6, 0.9, 1.1))
    assert before < 1.2 * slow
    assert after > 2 * before


@pytest.mark.parametrize(
    ("mach", "slope", "source"),
    [
        (0.6, 0.0736, "AFIT 83S-4"),
        (0.8, 0.0768, "CR-158922"),
        (0.9, 0.0948, "AFIT 83S-4"),
        (1.2, 0.091, "CR-158922"),
        (1.6, 0.068, "TP-3355"),
        (2.0, 0.052, "TP-3355"),
    ],
)
def test_lift_slope_is_close_to_published_values(mach, slope, source):
    """The sources differ among themselves by up to 25% at Mach 0.9."""
    gain = lift_and_drag(4, mach=mach)[0] - lift_and_drag(0, mach=mach)[0]
    assert gain / 4 == pytest.approx(slope, rel=0.15), source


def test_the_aircraft_is_unstable_when_slow_and_stable_when_supersonic():
    def stability(mach):
        x0, x4 = coefficients(1, mach=mach), coefficients(4, mach=mach)
        return (x4[4] - x0[4]) / (x4[2] - x0[2])  # positive: the lift acts behind the centre

    assert -0.08 < stability(0.15) < -0.01
    assert -0.06 < stability(0.8) < 0.0
    assert -0.03 < stability(0.9) < 0.0  # nearly neutral, as in AFIT 93D-34
    assert 0.12 < stability(1.2) < 0.28
    assert 0.12 < stability(1.6) < 0.28


# --- No jumps, no surprises ---


def test_nothing_jumps():
    """Walk through every input in small steps; every change must be small too.

    Inputs that act strongly get more steps. Each limit is just above the largest change a
    smooth stretch makes in one step, so little room is left for a jump to hide in.
    """
    chance = random.Random(3)
    walks = {  # input: (from, to, steps, largest change allowed per step)
        "alpha": (-180, 180, 1200, 0.04),
        "beta": (-90, 90, 600, 0.04),
        "mach": (0, 2.5, 250, 0.03),
        "tail": (-25, 25, 50, 0.02),
        "aileron": (-21.5, 21.5, 50, 0.005),
        "rudder": (-30, 30, 50, 0.01),
        "leading_edge_flap": (0, 25, 50, 0.01),
        "speed_brake": (0, 60, 50, 0.01),
    }
    for _ in range(30):
        case = {name: chance.uniform(low, high) for name, (low, high, *_) in walks.items()}
        for name, (low, high, steps, limit) in walks.items():
            previous = None
            for step in range(steps + 1):
                value = coefficients(**case | {name: low + (high - low) * step / steps})
                assert all(map(isfinite, value))
                if previous is not None:
                    jump = max(abs(a - b) for a, b in zip(value, previous, strict=True))
                    assert jump < limit, (name, case)
                previous = value


def test_no_jump_where_backwards_from_above_meets_backwards_from_below():
    above, below = coefficients(180), coefficients(-180)
    assert above == pytest.approx(below, abs=1e-9)


@pytest.mark.parametrize("mach", [0.1, 0.9, 1.8])
def test_air_always_takes_energy_away(mach):
    """Whatever the angles, air must slow the aircraft down, never push it along."""
    for alpha in range(-180, 181, 3):
        for beta in (-60, -20, 0, 20, 60):
            for flap, tail in ((0, 0), (25, -25), (10, 25)):
                x, y, z, *_ = coefficients(
                    alpha, beta, mach=mach, leading_edge_flap=flap, tail=tail
                )
                a, b = radians(alpha), radians(beta)
                along = x * cos(a) * cos(b) + y * sin(b) + z * sin(a) * cos(b)
                assert along < 0.0, (alpha, beta, flap, tail, degrees(along))
