"""The F-16A cockpit: do the instruments tell the truth, and in the right direction?

Expected dial angles are typed in here from the reference photographs, apart from the
program's own tables, so a wrong table is noticed.
"""

from dataclasses import replace
from functools import cache
from math import cos, degrees, radians, sin

import numpy as np
import pytest
from numpy.lib.stride_tricks import sliding_window_view
from panda3d.core import (
    GeomVertexReader,
    LineSegs,
    LPoint3f,
    LVector3f,
    NodePath,
    OmniBoundingVolume,
    Point2,
    TextureStage,
)

from f22sim.contracts import (
    AircraftState,
    ControlOutputs,
    FlightWarning,
    KeyState,
    PilotCommand,
    SimSnapshot,
    ViewSettings,
)
from f22sim.contracts.airspeed import calibrated_airspeed_knots
from f22sim.render import create_world_view, f16_exterior
from f22sim.render.f16_cockpit import AIRCRAFT_NAMES, F16Cockpit, faces, gauges, layout, structure
from f22sim.render.f16_cockpit.canvas import _STROKES, Canvas
from f22sim.render.f16_cockpit.head import Head
from f22sim.render.f16_cockpit.steady import LastGood

FEET = 0.3048
KNOT = 1852 / 3600
# Where the pilot looks, then roll, pitch and heading. Parts went missing in these views.
MISSING_PART_VIEWS = [
    ((45.0, -52.0), -132.028, -70.965, 51.818),
    ((45.0, -52.0), -164.634, -53.897, 102.801),
    ((45.0, -52.0), -176.202, 57.407, 297.922),
    ((45.0, -52.0), 139.322, 73.412, 99.34),
    ((45.0, -52.0), 68.742, 78.138, 319.698),
]


@pytest.fixture(scope="module")
def cockpit():
    return F16Cockpit(NodePath("aircraft"))


@pytest.fixture
def frame(make_frame):
    """A frame with any values of the snapshot, state or command replaced."""

    def make(command=None, state=None, power=0.5, roll=0.0, pitch=0.0, heading=0.0, **values):
        frame = make_frame(roll=roll, pitch=pitch, heading=heading, power=power)
        snapshot = replace(frame.snapshot, **values)
        snapshot = replace(snapshot, state=replace(snapshot.state, **(state or {})))
        return replace(frame, snapshot=snapshot, command=command or PilotCommand())

    return make


def turned_to(node) -> float:
    """Where a pointer points: degrees clockwise from the top, as the pilot sees it."""
    tip = node.getMat().xformVec(LVector3f(0, 0, 1))
    parent = node.getMat().xformVec(LVector3f(1, 0, 0))
    # The dials lean, but their right-hand direction is level: use it to measure.
    return np.degrees(np.arctan2(tip.x, parent.x)) % 360


# --- scales ---


@pytest.mark.parametrize(
    ("scale", "value", "angle"),
    [
        (gauges.AIRSPEED_KNOTS, 200, 130), (gauges.AIRSPEED_KNOTS, 400, 237),
        (gauges.AIRSPEED_KNOTS, 700, 315), (gauges.RPM_PERCENT, 0, 0),
        (gauges.RPM_PERCENT, 70, 172), (gauges.RPM_PERCENT, 90, 275),
        (gauges.NOZZLE_PERCENT, 20, 108), (gauges.NOZZLE_PERCENT, 80, 252),
        (gauges.FTIT_100C, 4, 150), (gauges.FTIT_100C, 8, 270), (gauges.OIL_PSI, 80, 360),
        (gauges.FUEL_FLOW_1000_PPH, 40, 180), (gauges.FUEL_100_LB, 10, 354),
        (gauges.CLIMB_1000_FPM, 0, 270), (gauges.CLIMB_1000_FPM, 2, 350),
        (gauges.CLIMB_1000_FPM, -2, 190),
    ],
)  # fmt: skip
def test_scales_match_the_photographs(scale, value, angle):
    assert scale.angle_deg(value) == pytest.approx(angle, abs=6)


@pytest.mark.parametrize("name", [n for n in dir(gauges) if isinstance(getattr(gauges, n),
                                                                       gauges.Scale)])  # fmt: skip
def test_scales_rise_and_stop_at_their_ends(name):
    scale = getattr(gauges, name)
    assert len(scale.values) == len(scale.angles_deg)
    assert list(scale.values) == sorted(scale.values)
    assert list(scale.angles_deg) == sorted(scale.angles_deg)
    assert scale.angle_deg(-1e9) == scale.angles_deg[0]
    assert scale.angle_deg(1e9) == scale.angles_deg[-1]


def test_painted_marks_are_where_the_pointer_points():
    """Looks at the pixels of the painted dial, just inside its edge."""
    picture = faces.main_panel()

    def brightness(place, radius, angle):
        u, v = place
        x, y = picture._px(u + radius * sin(radians(angle)), v + radius * cos(radians(angle)))
        return picture.pixels[int(y), int(x)].mean()

    for place, radius, scale, values in (
        (faces.RPM, 0.90, gauges.RPM_PERCENT, (20, 60, 90)),
        (faces.AIRSPEED, 1.38, gauges.AIRSPEED_KNOTS, (100, 300, 600)),
        (faces.FUEL_FLOW, 0.90, gauges.FUEL_FLOW_1000_PPH, (10, 40, 80)),
    ):
        for value in values:
            assert brightness(place, radius, scale.angle_deg(value)) > 0.5
    # Between two marks the dial is black.
    assert brightness(faces.RPM, 0.90, gauges.RPM_PERCENT.angle_deg(17.5)) < 0.1


def test_every_label_can_be_written():
    panels = faces.LEFT_CONSOLE + faces.RIGHT_CONSOLE
    words = [title for title, _, _ in panels]
    words += [word for _, _, controls in panels for control in controls for word in control[3:]]
    words += [word for row in faces.CAUTIONS for word in row]
    assert set("".join(words)) - {" "} <= set(_STROKES)


# --- values worked out from the snapshot ---


def test_airspeed_dial_at_sea_level_reads_the_true_speed():
    for knots in (100, 400, 600):
        mps = knots * KNOT
        shown = calibrated_airspeed_knots(0.5 * 1.225 * mps**2, mps / 340.294)
        assert shown == pytest.approx(knots, rel=1e-3)


def test_airspeed_dial_reads_less_high_up():
    # 30 000 ft and Mach 0.8, worked out by hand with the subsonic pitot formula: 304 knots.
    # The true speed there is about 471 knots.
    pressure_pa = 30089.0
    q = 0.7 * pressure_pa * 0.8**2
    assert calibrated_airspeed_knots(q, 0.8) == pytest.approx(305, abs=3)


def test_airspeed_has_no_jump_at_the_speed_of_sound():
    q = [0.7 * 101325.0 * m * m for m in (0.9999, 1.0001)]
    below, above = (calibrated_airspeed_knots(*x) for x in zip(q, (0.9999, 1.0001),
                                                                     strict=True))  # fmt: skip
    assert above - below == pytest.approx(0.13, abs=0.1)
    # Faster than sound at sea level the dial still reads the true speed.
    mach = 1.2
    shown = calibrated_airspeed_knots(0.7 * 101325.0 * mach**2, mach)
    assert shown == pytest.approx(mach * 661.5, rel=2e-3)


def test_airspeed_is_zero_when_parked():
    assert calibrated_airspeed_knots(0.0, 0.0) == 0.0


def test_number_wheels_roll_over():
    assert gauges.drum_positions(12300, 100, 3) == [1, 2, 3]
    assert gauges.drum_positions(9950, 100, 3) == [0.5, 9.5, 9.5]  # all three on the move
    assert gauges.drum_positions(9500, 100, 3) == [0, 9, 5]
    assert gauges.drum_positions(-50, 100, 3) == [0, 0, 0]


@pytest.mark.parametrize(("feet", "shown"), [(-250, 99750), (-400, 99600), (0, 0), (35000, 35000)])
def test_the_altimeter_counts_back_past_zero(feet, shown):
    assert gauges.altimeter_feet(feet) == shown


def test_fuel_flow_is_measured_from_the_fuel(frame):
    flow = gauges.FuelFlow()
    for i in range(121):
        flow.update(frame(time_s=i / 60, state={"fuel_kg": 2000 - i / 60}).snapshot)
    assert flow.pph == pytest.approx(3600 / 0.45359237, rel=1e-3)  # 1 kg per second
    flow.update(frame(time_s=0.0, state={"fuel_kg": 2000}).snapshot)  # restarted
    assert 0 < flow.pph < 50000


# --- the moving parts ---


def test_pointers_turn_to_their_values(cockpit, frame):
    cockpit.update(
        frame(airspeed_mps=200 * KNOT, mach=200 * KNOT / 340.294, altitude_m=12250 * FEET,
              dynamic_pressure_pa=0.5 * 1.225 * (200 * KNOT) ** 2,
              climb_rate_mps=-2000 * FEET / 60, state={"fuel_kg": 2000 * 0.45359237})
    )  # fmt: skip
    assert turned_to(cockpit._airspeed) == pytest.approx(130, abs=1)
    assert turned_to(cockpit._altimeter) == pytest.approx(90, abs=0.1)  # 250 of 1000 feet
    assert turned_to(cockpit._climb) == pytest.approx(190, abs=0.1)
    assert turned_to(cockpit._fuel_front) == pytest.approx(354, abs=1)  # half of 2000 lb


# A frame high up, where true and calibrated airspeed, and all the wheels, differ clearly.
# 30 000 ft standard day: 30 089 Pa. Mach 0.8 there is 304 knots on the dial (by hand).
HIGH = {
    "airspeed_mps": 471 * KNOT, "mach": 0.8, "dynamic_pressure_pa": 0.7 * 30089.0 * 0.8**2,
    "altitude_m": 32750 * FEET,
}  # fmt: skip


def digits(wheels) -> list[float]:
    """What number wheels show, read from how far each strip has moved."""
    return [round(tex_offset(wheel).y * 10, 3) for wheel in wheels.wheels]


def test_the_airspeed_dial_shows_calibrated_airspeed_and_mach(cockpit, frame):
    cockpit.update(frame(**HIGH))
    pointer = turned_to(cockpit._airspeed)
    # 304 knots lies just past the 3 of the dial, which is at 192 degrees on the photograph.
    assert pointer == pytest.approx(194, abs=2)
    # The Mach disc turns under the pointer: find the number painted there.
    painted = (pointer - turned_to(cockpit._mach)) % 360
    assert painted == pytest.approx(gauges.MACH.angle_deg(0.8), abs=0.1)
    for mach in (0.4, 0.8, 1.2, 1.6, 2.0):
        cockpit.update(frame(**{**HIGH, "mach": mach}))
        painted = (turned_to(cockpit._airspeed) - turned_to(cockpit._mach)) % 360
        assert mach_painted_at(painted) == pytest.approx(mach, abs=0.011)


def mach_painted_at(angle) -> float:
    """Reads the disc's own marks: the angles must grow to the right, 0.2 between numbers."""
    marks = {0.4: 0, 0.6: 26, 0.8: 52, 1.0: 78, 1.2: 118, 1.4: 158, 1.6: 198, 1.8: 238, 2.0: 278}
    return min(marks, key=lambda mach: abs((marks[mach] - angle + 180) % 360 - 180))


def test_mach_numbers_never_touch_each_other():
    """Goes round the disc through the middle of the numbers and measures the dark gaps."""
    picture = faces.mach_disc()
    for low in (1.0, 1.2, 1.4, 1.6, 1.8):
        a, b = (gauges.MACH.angle_deg(low + d) for d in (0.0, 0.2))
        lit = []
        for i in range(400):
            angle = a + (b - a) * i / 400
            pixels = [
                picture._px(*picture.at_angle(0, 0, r, angle)) for r in np.arange(0.66, 0.85, 0.01)
            ]
            lit.append(max(picture.pixels[int(y), int(x)].mean() for x, y in pixels) > 0.3)
        gap = longest_run(lit, False) / 400 * radians(b - a) * 0.75
        assert gap > 0.05  # inches; the strokes are 0.036 wide


def longest_run(values, wanted) -> int:
    best = run = 0
    for value in values:
        run = run + 1 if value == wanted else 0
        best = max(best, run)
    return best


def test_number_wheels_show_the_digits(cockpit, frame):
    cockpit.update(frame(**HIGH, state={"fuel_kg": 4700 * 0.45359237}))
    assert digits(cockpit._altitude_wheels) == pytest.approx([3, 2, 7.5], abs=0.01)
    assert turned_to(cockpit._altimeter) == pytest.approx(270, abs=0.1)
    assert digits(cockpit._fuel_wheels) == pytest.approx([0, 4, 7], abs=0.01)
    cockpit.update(frame(altitude_m=-250 * FEET))
    assert digits(cockpit._altitude_wheels) == pytest.approx([9, 9, 7.5], abs=0.01)
    assert turned_to(cockpit._altimeter) == pytest.approx(270, abs=0.1)
    # Burn 1 kg per second: 7937 pounds per hour.
    for i in range(61):
        cockpit.update(frame(time_s=1000 + i / 60, state={"fuel_kg": 2000 - i / 60}))
    assert digits(cockpit._flow_wheels) == pytest.approx([0, 7.37, 9.37], abs=0.4)


def test_the_painted_digit_stands_where_the_wheel_stops():
    """Digit 7 is painted between 7 and 8 tenths of the strip, counted from the bottom."""
    for wheel in (faces.number_wheel(), faces.number_wheel(hatched_zero=True)):
        rows = wheel.pixels.shape[0]
        for digit in range(10):
            strip = wheel.pixels[round(rows * (9 - digit) / 10) : round(rows * (10 - digit) / 10)]
            assert strip.max() > 0.8
    hatched = faces.number_wheel(hatched_zero=True).pixels
    plain = faces.number_wheel().pixels
    changed = np.abs(hatched - plain).max(axis=(1, 2)) > 0.1
    assert not changed[: round(len(changed) * 0.9)].any()  # only the 0 differs


def test_engine_pointers(cockpit, frame):
    # Angles typed in from the photographs. Full dry power: 92 percent, 930 C, 5 percent, 55 psi.
    cockpit.update(frame(power=1.0))
    assert turned_to(cockpit._rpm) == pytest.approx(280, abs=2)
    assert turned_to(cockpit._ftit) == pytest.approx(343, abs=2)
    assert turned_to(cockpit._nozzle) == pytest.approx(69, abs=2)
    assert turned_to(cockpit._oil) == pytest.approx(283, abs=2)
    cockpit.update(frame(power=2.0))  # afterburner opens the nozzle
    assert turned_to(cockpit._nozzle) == pytest.approx(278, abs=2)


def test_fuel_clock_and_cabin_pointers(cockpit, frame):
    cockpit.update(
        frame(time_s=1830.0, altitude_m=4000 * FEET, state={"fuel_kg": 5000 * 0.45359237})
    )
    for pointer in (cockpit._fuel_front, cockpit._fuel_back):  # 2500 lb each: right, level
        assert turned_to(pointer) == pytest.approx(85, abs=2)
    # Flights start at 10:00:00, so this is 10:30:30.
    assert turned_to(cockpit._hours) == pytest.approx(315, abs=0.5)
    assert turned_to(cockpit._minutes) == pytest.approx(183, abs=0.1)
    assert turned_to(cockpit._seconds) == pytest.approx(180, abs=0.1)
    assert turned_to(cockpit._cabin) == pytest.approx(26, abs=1)


@pytest.mark.parametrize(("heading", "name"), [(30, "3"), (90, "E"), (210, "21"), (330, "33")])
def test_the_standby_compass_shows_the_heading_in_its_middle(cockpit, frame, heading, name):
    cockpit.update(frame(heading=heading))
    # The window shows 1.5 of the strip's 9 inches; its middle is 0.75 further.
    middle = (tex_offset(cockpit._magnetic).x * 9.0 + 0.75) % 9.0
    strip = faces.standby_compass()

    def cut(picture, inches, height):
        x, y = (int(p) for p in picture._px(inches, height))
        return picture.pixels[y - 7 : y + 7, x - 12 : x + 12].ravel()

    likeness = {}
    for words in ("N", "3", "6", "E", "12", "15", "S", "21", "24", "W", "30", "33"):
        alone = Canvas(-1, 1, 2, 2, strip.sharpness, (0.03, 0.03, 0.03))
        alone.text(words, 0, 0, 0.22, weight=0.17)
        likeness[words] = np.corrcoef(cut(strip, middle, 0.08), cut(alone, 0, 0))[0, 1]
    assert max(likeness, key=likeness.get) == name


def test_the_turn_needle_and_the_slip_ball(cockpit, frame):
    cockpit.update(frame(state={"rates_body_radps": (0, 0, radians(3))}))  # turning right
    assert cockpit._turn_needle.getX() / 0.0254 == pytest.approx(0.15, abs=1e-3)
    assert cockpit._slip_ball.getX() == pytest.approx(0, abs=1e-9)
    # Right wing 6 degrees low and not turning: gravity pulls the ball to the right. The
    # accelerometer feels the push that holds the aircraft up: up, and to the left.
    low = radians(6)
    cockpit.update(frame(accelerometer_body_g=(0.0, -sin(low), -cos(low))))
    assert cockpit._slip_ball.getX() / 0.0254 == pytest.approx(0.135, abs=1e-3)
    # The needle and ball that move are the painted ones, not empty nodes.
    for node in (cockpit._turn_needle, cockpit._slip_ball):
        assert node.node().getNumGeoms() == 1


BAD = [float("nan"), float("inf")]


@pytest.mark.parametrize("bad", BAD)
@pytest.mark.parametrize(
    "name", ["mach", "dynamic_pressure_pa", "alpha_rad", "altitude_m", "climb_rate_mps", "time_s",
             "accelerometer_body_g", "fuel_kg", "engine_power", "attitude", "rates_body_radps"],
)  # fmt: skip
def test_a_bad_number_leaves_the_instruments_as_they_were(cockpit, frame, name, bad):
    good = frame(roll=20, pitch=5, heading=70, **HIGH, state={"fuel_kg": 2000.0})
    cockpit.update(good)
    cockpit.update(good)

    def places():
        nodes = cockpit.root.findAllMatches("**")
        return [
            (n.getMat(), n.isHidden(), n.getTexOffset(TextureStage.getDefault())) for n in nodes
        ]

    before = places()
    count = {"accelerometer_body_g": 3, "engine_power": 2, "attitude": 4, "rates_body_radps": 3}
    value = (bad,) * count[name] if name in count else bad
    if hasattr(good.snapshot, name):
        snapshot = replace(good.snapshot, **{name: value})
    else:
        snapshot = replace(good.snapshot, state=replace(good.snapshot.state, **{name: value}))
    cockpit.update(replace(good, snapshot=snapshot))
    assert places() == before


def test_bad_numbers_in_the_very_first_frame():
    nan = float("nan")
    head = LastGood()
    state = AircraftState((0.0,) * 3, (0.0,) * 3, (nan,) * 4, fuel_kg=nan)
    snapshot = SimSnapshot(nan, 0, state, nan, nan, nan, nan, 0.0, 1.0, nan, nan, 0.0)
    clean, command = head.clean(snapshot, PilotCommand(pitch=nan))
    assert clean.state.attitude == (1.0, 0.0, 0.0, 0.0)
    assert (clean.mach, clean.altitude_m, clean.state.fuel_kg, command.pitch) == (0, 0, 0, 0)


@pytest.mark.parametrize("heading", [0, 90, 200, 359.9])
def test_the_compass_shows_the_heading_at_the_top(cockpit, frame, heading):
    cockpit.update(frame(heading=heading))
    # Turning right makes the card turn left, so the heading's own mark comes to the top.
    assert (turned_to(cockpit._compass) + heading) % 360 == pytest.approx(0, abs=0.1) or (
        turned_to(cockpit._compass) + heading
    ) % 360 == pytest.approx(360, abs=0.1)


def ball_nodes(cockpit, standby):
    if standby:
        return cockpit._standby_bank, cockpit._standby_pitch
    return cockpit._bank, cockpit._pitch


def pitch_painted_at(card, up_inches=0.0) -> float:
    """The degree of pitch painted on the part of the ball this far above its middle."""
    best, shown = 1e9, None
    for geom in card.node().getGeoms():
        data = geom.getVertexData()
        place, look = GeomVertexReader(data, "vertex"), GeomVertexReader(data, "anchor")
        while not place.isAtEnd():
            x, _, z = place.getData3()
            v = look.getData4()[1]
            away = abs(x / 0.0254) + abs(z / 0.0254 - up_inches)
            if away < best:
                best, shown = away, v
    shown += tex_offset(card).y
    return (shown - 0.5) * 2 * faces.BALL_TOP_DEG


def tex_offset(node):
    return node.getTexOffset(TextureStage.getDefault())


@pytest.mark.parametrize("standby", [False, True])
@pytest.mark.parametrize("pitch", [-80, -10, 0, 25, 89])
def test_the_middle_of_the_attitude_ball_shows_the_pitch(cockpit, frame, standby, pitch):
    _, card = ball_nodes(cockpit, standby)
    cockpit.update(frame(pitch=pitch))
    assert pitch_painted_at(card) == pytest.approx(pitch, abs=0.01)
    assert pitch_painted_at(card, 0.6) > pitch + 5  # sky is above, earth below


@pytest.mark.parametrize("standby", [0, 1])
def test_the_attitude_ball_banks_like_the_horizon(cockpit, frame, standby):
    bank, _ = ball_nodes(cockpit, standby)
    cockpit.update(frame(roll=30))
    # Right wing down: the horizon turns to the left, so its right end rises.
    assert turned_to(bank) == pytest.approx(330, abs=0.1)
    # The pointer at the bottom swings with it, to the right: the bank marks do not move.
    mark = cockpit._bank_marks[standby]
    down = mark.getMat().xformVec(LVector3f(0, 0, -1))
    assert down.x == pytest.approx(0.5, abs=1e-3)


def test_the_ball_is_painted_sky_above_and_earth_below():
    picture = faces.attitude_ball()

    def colour(x, pitch):
        column, row = picture._px(x, pitch)
        return picture.pixels[int(row), int(column)]

    for pitch in (5, 85, 125):
        assert colour(35, pitch)[2] > colour(35, pitch)[0]
        assert colour(35, -pitch)[0] > colour(35, -pitch)[2]


def test_the_angle_of_attack_tape(cockpit, frame):
    for alpha in (-10, 0, 15, 90):
        cockpit.update(frame(alpha_rad=radians(alpha)))
        offset = cockpit._alpha.getTexOffset(TextureStage.getDefault()).y
        expected = min(alpha, 27)  # the tape stops before its end
        assert offset * 2 * faces.ALPHA_TAPE_DEG == pytest.approx(expected, abs=1e-3)


@pytest.mark.parametrize(("alpha", "light"), [(5, "fast"), (13, "on speed"), (20, "slow")])
def test_approach_lights(cockpit, frame, alpha, light):
    cockpit.update(frame(alpha_rad=radians(alpha)))
    lit = [name for name, node in cockpit.approach_lights.items() if not node.isHidden()]
    assert lit == [light]


def test_approach_symbols_are_in_the_right_lamp(cockpit):
    """Slow is the red V at the top (lower the nose), fast the yellow one at the bottom."""
    slow, middle, fast = (cockpit.approach_lights[n] for n in ("slow", "on speed", "fast"))
    assert slow.getZ() > middle.getZ() > fast.getZ()
    colours = []
    for node in (slow, fast):
        geom = node.find("**/+GeomNode").node().getGeom(0)
        reader = GeomVertexReader(geom.getVertexData(), "color")
        colours.append(tuple(reader.getData4()))  # a copy
    assert colours[0][1] < 0.3 < 0.6 < colours[1][1]  # red has little green, yellow has much


def test_warning_lights(cockpit, frame):
    cockpit.update(frame())
    assert cockpit.master_caution.isHidden()
    cockpit.update(frame(warnings=frozenset({FlightWarning.OVER_G})))
    assert not cockpit.master_caution.isHidden()
    assert all(lamp.isHidden() for lamp in cockpit.fuel_low)
    cockpit.update(frame(warnings=frozenset({FlightWarning.LOW_FUEL})))
    assert not any(lamp.isHidden() for lamp in cockpit.fuel_low)


def test_stick_and_throttle_move_the_right_way(cockpit, frame):
    grip = LVector3f(0, 0, 1)
    cockpit.update(frame(command=PilotCommand(pitch=1.0)))  # pull
    assert cockpit.stick.getQuat().xform(grip).y < -0.01
    cockpit.update(frame(command=PilotCommand(roll=1.0)))
    assert cockpit.stick.getQuat().xform(grip).x > 0.01
    places = []
    for throttle, burner in ((0, False), (1, False), (1, True)):
        cockpit.update(frame(command=PilotCommand(throttle=throttle, afterburner=burner)))
        places.append(cockpit.throttle.getY())
    assert places == sorted(set(places))


def test_the_right_pedal_goes_forward_in_right_yaw(cockpit, frame):
    cockpit.update(frame(command=PilotCommand(yaw=1.0)))
    left, right = cockpit.pedals
    assert left.getX() < 0 < right.getX()
    assert right.getY() > left.getY() + 0.02


def test_nothing_is_added_while_flying(cockpit, frame):
    before = cockpit.root.findAllMatches("**").getNumPaths()
    for i in range(50):
        cockpit.update(frame(roll=7 * i, pitch=i, altitude_m=100.0 * i, time_s=float(i)))
    assert cockpit.root.findAllMatches("**").getNumPaths() == before


@pytest.mark.parametrize("opened_deg", [0.0, 30.0])
def test_the_speed_brake_window_shows_the_brake_and_not_the_switch(cockpit, frame, opened_deg):
    controls = ControlOutputs(speedbrake_rad=radians(opened_deg))
    switch = PilotCommand(speedbrake=not opened_deg)  # the brake still has to move
    cockpit.update(frame(command=switch, state={"controls": controls}))
    assert cockpit._brake_open.isHidden() == (opened_deg == 0.0)
    assert cockpit._brake_shut.isHidden() == (opened_deg > 0.0)


# --- in the world ---


@cache
def fixed_corners():
    """The corners of every triangle of the fixed parts, in inches."""
    return np.array(structure.fixed_parts()._corners, dtype=float)


def lowest_free_view_deg(right_deg) -> float:
    """How far down the pilot sees the outside in this direction, by trying rays of sight."""
    corners = fixed_corners()
    a, b, c = (corners[:, i] + (0, layout.HEAD_BACK_M / 0.0254, 0) for i in range(3))
    normal = np.cross(b - a, c - a)
    for tenth in range(0, 700):
        turn, down = radians(right_deg), radians(tenth / 10)
        ray = np.array((sin(turn) * cos(down), cos(turn) * cos(down), -sin(down)))
        slope = normal @ ray
        slope[abs(slope) < 1e-9] = 1e-9  # seen exactly from the edge
        hit = ((a * normal).sum(1) / slope)[:, None] * ray
        inside = hit @ ray > 1.0
        for p, q in ((a, b), (b, c), (c, a)):
            inside &= (np.cross(q - p, hit - p) * normal).sum(1) >= 0
        if inside.any():
            return tenth / 10
    return 70.0


def test_published_views_out():
    # Published: 15 degrees down over the nose and 40 (some say 44) over the side.
    # The HUD hides the nose straight ahead, so look past it.
    assert lowest_free_view_deg(12) == pytest.approx(15, abs=1)
    for side in (-90, 90):
        assert 40 <= lowest_free_view_deg(side) <= 44.5
    assert layout.HUD_BOTTOM_RAD < 0 < layout.HUD_TOP_RAD


def test_it_joins_the_outside_model():
    assert layout.EYE_M == f16_exterior.PILOT_EYE
    corners = fixed_corners().reshape(-1, 3) * 0.0254
    corners = (
        corners + np.array(layout.EYE_M) + (0, layout.HEAD_BACK_M, 0)
    )  # to the aircraft's axes
    for x, y, z in f16_exterior.cockpit_edge():
        for side in (-1, 1):  # the sill has a corner on every corner of the skin's edge
            assert np.linalg.norm(corners - (side * x, y, z), axis=1).min() < 1e-4


def test_the_canopy_arch_is_where_the_outside_model_has_it():
    corners = fixed_corners().reshape(-1, 3) * 0.0254
    corners = corners + np.array(layout.EYE_M) + (0, layout.HEAD_BACK_M, 0)
    for edge in f16_exterior.canopy_arch():
        for point in edge:
            assert np.linalg.norm(corners - point, axis=1).min() < 1e-4


def test_the_side_walls_are_closed_below_the_sill():
    for right in (*range(35, 136, 10), *range(-135, -34, 10)):
        edge = lowest_free_view_deg(right)
        for down in np.arange(edge + 1.0, 80.0, 2.0):
            turn, dip = radians(right), radians(down)
            way = np.array((sin(turn) * cos(dip), cos(turn) * cos(dip), -sin(dip)))
            assert blocked(np.array(layout.EYE_M), 2.0 * way), (right, down)


def test_leaning_past_the_headrest():
    head = Head()
    for right, aside in ((0, 0), (75, 0), (-75, 0), (155, 7), (-155, -7)):
        head.look_at((right, -5.0))
        assert head.lean_m[0] == pytest.approx(aside * 0.0254)
        assert head.lean_m[1:] == ((0, 0) if not aside else pytest.approx((0.0508, 0.0127)))
    places = []
    for right in range(0, 156):
        head.look_at((float(right), -5.0))
        places.append(head.lean_m)
    assert np.abs(np.diff(places, axis=0)).max() < 0.006  # no jump on the way


def test_the_first_look_shows_the_hud_glass_and_the_airspeed():
    half_height = degrees(np.arctan(np.tan(radians(35)) * 9 / 16))  # 70 degrees wide, 16:9
    centre = layout.LOOK_AHEAD_DEG[1]
    assert degrees(layout.HUD_TOP_RAD) < centre + half_height
    x, y, z = layout.MAIN_PANEL.at(faces.AIRSPEED[0], faces.AIRSPEED[1] - 1.5)  # its lower edge
    down = degrees(np.arctan2(z, y + layout.HEAD_BACK_M / 0.0254))
    assert centre - half_height < down


@pytest.fixture(scope="module")
def f16_view(base):
    view = create_world_view(base, ViewSettings("low", radians(70), 40000.0), "f16")
    yield view
    view.root.removeNode()


def test_only_the_f16_gets_this_cockpit(f16_view):
    assert set(AIRCRAFT_NAMES) == {"f16", "f16_validation"}
    assert not f16_view.aircraft.root.find("**/f16_cockpit").isEmpty()
    assert f16_view.aircraft.root.find("**/cockpit").isEmpty()


def test_wing_and_fin_are_seen_when_looking_back(base, f16_view, make_frame):
    f16_view.update(make_frame(press=["camera"]))
    lens = base.cam.node().getLens()
    body = f16_view.aircraft.root.find("**/body").node().getGeom(0).getVertexData()
    skin = GeomVertexReader(body, "vertex")
    corners = [tuple(skin.getData3()) for _ in range(body.getNumRows())]
    top = max(corners, key=lambda p: p[2])
    try:
        for way in (1, -1):
            f16_view.f16.head.look_at((way * 155.0, -5.0))
            f16_view.f16.place_camera(base.camera, f16_view.aircraft.root.getQuat())
            for point in ((way * 4.5, -1.7, 0.0), top):  # wing tip, top of the fin
                spot = base.cam.getRelativePoint(f16_view.aircraft.root, point)
                assert lens.project(spot, Point2())
                # Nothing of the cockpit is in the line of sight.
                eye = np.array(f16_view.aircraft.root.getRelativePoint(base.camera, (0, 0, 0)))
                assert not blocked(eye, np.array(point) - eye)
    finally:
        f16_view.update(make_frame(press=["camera"]))
    assert not f16_view.in_cockpit


def blocked(eye, ray) -> bool:
    corners = fixed_corners() * 0.0254
    corners = corners + np.array(layout.EYE_M) + (0, layout.HEAD_BACK_M, 0) - eye
    a, b, c = (corners[:, i] for i in range(3))
    normal = np.cross(b - a, c - a)
    slope = normal @ ray
    slope[abs(slope) < 1e-12] = 1e-12
    far = (a * normal).sum(1) / slope
    inside = (far > 0) & (far < 1)
    for p, q in ((a, b), (b, c), (c, a)):
        inside &= (np.cross(q - p, far[:, None] * ray - p) * normal).sum(1) >= 0
    return bool(inside.any())


@pytest.fixture
def cockpit_picture(base, f16_view, make_frame):
    """Take a picture from the pilot's seat, of the aircraft only."""
    others = [n for n in f16_view.root.getChildren() if n != f16_view.aircraft.root]
    for node in others:
        node.stash()
    f16_view.update(make_frame(press=["camera"]))

    def take(look, **attitude):
        f16_view.update(make_frame(**attitude))
        f16_view.f16.head.look_at(look)
        f16_view.f16.place_camera(base.camera, make_frame(**attitude).snapshot.state.attitude)
        base.graphicsEngine.renderFrame()
        base.graphicsEngine.renderFrame()
        shot = base.win.getScreenshot()
        pixels = np.frombuffer(bytes(shot.getRamImageAs("RGB")), np.uint8)
        return pixels.reshape(shot.getYSize(), shot.getXSize(), 3).astype(int)

    yield take
    for node in others:
        node.unstash()
    f16_view.update(make_frame(press=["camera"]))


def test_no_part_goes_missing_at_the_edge_of_the_picture(base, f16_view, cockpit_picture):
    """Panda3D leaves out what it thinks is not in view. It must not be wrong about that."""
    aircraft = f16_view.aircraft.root.node()
    try:
        for look, roll, pitch, heading in MISSING_PART_VIEWS:
            attitude = {"roll": roll, "pitch": pitch, "heading": heading}
            seen = cockpit_picture(look, **attitude)
            aircraft.setBounds(OmniBoundingVolume())
            aircraft.setFinal(True)  # leave nothing out
            everything = cockpit_picture(look, **attitude)
            aircraft.clearBounds()
            aircraft.setFinal(False)
            assert (abs(seen - everything).max(axis=2) > 10).sum() == 0
    finally:
        aircraft.clearBounds()
        aircraft.setFinal(False)


def test_nothing_is_too_close_to_be_drawn(base, cockpit_picture):
    lens = base.cam.node().getLens()
    for right, up in (
        (0, -17.5),
        (0, -34),
        (45, -52),
        (75, -20),
        (110, -12),
        (155, -5),
        (155, -40),
    ):
        for side in (1, -1):
            look = (float(side * right), float(up))
            seen = cockpit_picture(look)
            near = lens.getNear()
            lens.setNear(0.03)
            try:
                everything = cockpit_picture(look)
            finally:
                lens.setNear(near)
            changed = abs(seen - everything).max(axis=2) > 40
            # A thin edge may fall on the next pixel; something cut off leaves a patch.
            patches = sliding_window_view(changed, (3, 3)).all(axis=(2, 3))
            assert not patches.any(), look


def test_the_hud_can_be_attached(base, f16_view, make_frame):
    cross = LineSegs()
    cross.setColor(0, 1, 0, 1)
    cross.setThickness(5)
    for a, b in (((-3, 100, 0), (3, 100, 0)), ((0, 100, -3), (0, 100, 3))):
        cross.moveTo(*a)
        cross.drawTo(*b)
    node = f16_view.f16.attach_hud(NodePath(cross.create()))
    outside = f16_view.aircraft.root
    f16_view.update(make_frame(press=["camera"]))
    assert outside.getRelativePoint(node, (0, 0, 0)) == LPoint3f(*layout.EYE_M)
    assert outside.getRelativeVector(node, (1, 2, 3)) == LVector3f(1, 2, 3)
    assert not node.isHidden() and not f16_view.f16.root.isHidden()
    at = Point2()
    base.cam.node().getLens().project(base.cam.getRelativePoint(node, (0, 100, 0)), at)
    base.graphicsEngine.renderFrame()
    base.graphicsEngine.renderFrame()
    shot = base.win.getScreenshot()
    x = round((at.x + 1) / 2 * shot.getXSize())
    y = round((at.y + 1) / 2 * shot.getYSize())
    pixels = np.frombuffer(bytes(shot.getRamImageAs("RGB")), np.uint8)
    pixels = pixels.reshape(shot.getYSize(), shot.getXSize(), 3).astype(int)
    near = pixels[y - 2 : y + 3, x - 2 : x + 3].reshape(-1, 3)
    assert (near[:, 1] - near[:, 0]).max() > 200  # plain bright green, through the glass
    f16_view.update(make_frame(press=["camera"]))
    assert f16_view.f16.root.isHidden()  # outside, it goes away with the cockpit
    node.removeNode()


def look_after(seconds, held, fps=60.0, start=()):
    """Where the pilot looks after holding these actions. `start` is held for 3 s before."""
    head = Head()
    for actions, time_s in ((start, 3.0 if start else 0.0), (held, seconds)):
        for _ in range(round(time_s * fps)):
            head.update(frozenset(actions), 1 / fps)
    return head.look_deg


@pytest.mark.parametrize(
    ("held", "right", "up"),
    [
        (["look_left"], -75, -20), (["look_right"], 75, -20), (["look_down"], 0, -34),
        (["look_left", "look_down"], -45, -52), (["look_right", "look_down"], 45, -52),
        (["look_back"], 155, -5), (["look_back", "look_left"], -155, -5),
        (["look_left", "look_right", "look_down"], 0, -34),
        (["look_left", "look_right"], *layout.LOOK_AHEAD_DEG), ([], *layout.LOOK_AHEAD_DEG),
    ],
)  # fmt: skip
def test_held_keys_turn_the_head(held, right, up):
    assert look_after(3.0, held) == (right, up)


def test_a_glance_is_smooth_quick_and_comes_back():
    turned = [look_after(n / 60, ["look_left"])[0] for n in range(121)]
    steps = np.diff(turned)
    assert (steps <= 0).all()  # never swings back
    assert min(turned) >= -75  # nor past the target
    assert abs(steps).max() < 6  # degrees in one frame: no jump
    assert abs(steps[0]) < 2  # and a gentle start
    assert turned[36] < -0.95 * 75  # nearly there after 0.6 s
    assert look_after(3.0, [], start=["look_left"]) == layout.LOOK_AHEAD_DEG


@pytest.mark.parametrize("fps", [20, 40, 140])
def test_glances_do_not_depend_on_the_frame_rate(fps):
    held = ["look_right", "look_down"]
    assert look_after(0.25, held, fps) == pytest.approx(look_after(0.25, held, 1000), abs=1e-6)


def test_the_camera_key_and_glances_in_the_simulator(base, f16_view, make_frame):
    def look(press=(), held=(), paused=True):
        frame = make_frame(press=press, paused=paused)
        f16_view.update(replace(frame, keys=KeyState(frozenset(held), frozenset(press))))
        ahead = f16_view.aircraft.root.getRelativeVector(base.camera, (0, 1, 0))
        return degrees(np.arctan2(ahead.x, ahead.y)), degrees(np.arcsin(ahead.z))

    straight = pytest.approx(layout.LOOK_AHEAD_DEG, abs=0.01)
    assert look(press=["camera"]) == straight
    assert f16_view.in_cockpit
    eye = f16_view.aircraft.root.getRelativePoint(base.camera, (0, 0, 0))
    assert tuple(eye) == pytest.approx(layout.EYE_M, abs=1e-4)
    for _ in range(120):  # paused all the time
        there = look(held=["look_left"])
    assert there == pytest.approx((-75, -20), abs=0.01)
    look(press=["camera"])
    assert not f16_view.in_cockpit
    assert look(press=["camera"]) == straight  # coming back in, the pilot looks ahead
    look(press=["camera"])
    assert not f16_view.in_cockpit


def test_drawing_it_prints_nothing_and_leaves_the_hud_glass_clear(
    base, f16_view, make_frame, capfd
):
    f16_view.update(make_frame(press=["camera"]))
    assert f16_view.in_cockpit

    def picture():
        base.graphicsEngine.renderFrame()
        texture = base.win.getScreenshot()
        pixels = np.frombuffer(texture.getRamImageAs("RGB"), np.uint8)
        return pixels.reshape(180, 320, 3).astype(float)

    with_cockpit = picture()
    f16_view.aircraft.root.hide()
    without = picture()
    f16_view.aircraft.root.show()
    f16_view.update(make_frame(press=["camera"]))
    # Panda3D's pictures start at the bottom row.
    change = abs(with_cockpit - without).mean(axis=2)
    assert change[118:168, 142:178].max() < 15  # only a faint tint
    assert change[5:35, 130:240].mean() > 40  # the panel
    printed = capfd.readouterr()
    assert printed.out + printed.err == ""
