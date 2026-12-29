"""What the numbers and scales on the HUD say."""

from dataclasses import replace
from math import inf, isfinite, nan, radians

import numpy as np
import pytest

from f22sim.contracts.airspeed import calibrated_airspeed_knots
from f22sim.contracts.rotations import quaternion_from_euler
from f22sim.ui import symbols
from f22sim.ui.hud import GoodValues, Hud, MostG
from f22sim.ui.projection import GlassEdges, LadderAim
from f22sim.ui.strokes import text_lines
from f22sim.ui.symbols import Readings


def has_text(drawn, text, x, y, align=0.0) -> bool:
    """Whether exactly these strokes are among the drawn lines."""
    wanted = text_lines(text, x, y, align)
    return all(np.isclose(drawn, line, atol=1e-6).all(axis=(1, 2)).any() for line in wanted)


def test_numbers_as_text():
    assert symbols.speed_text(324.6) == "325"
    assert symbols.height_text(13123.4) == "13,120"
    assert symbols.height_text(-252.0) == "-250"
    assert symbols.height_text(-2.0) == "0"
    assert symbols.heading_text(7.2) == "007"
    assert symbols.heading_text(359.8) == "000"
    assert symbols.g_text(-0.04) == "0.0"
    assert symbols.g_text(-1.26) == "-1.3"
    assert symbols.mach_text(0.876) == "0.88"


def test_the_scales_put_each_number_where_it_belongs():
    speed = np.concatenate(symbols.speed_scale(330.0))
    x = -symbols.SCALE_X - 0.4
    assert has_text(speed, "40", x, symbols.SCALE_Y + 70 * symbols.SPEED_DEG_PER_KNOT, 1)
    assert has_text(speed, "25", x, symbols.SCALE_Y - 80 * symbols.SPEED_DEG_PER_KNOT, 1)
    assert has_text(speed, "330", -symbols.SCALE_X - 0.45, symbols.SCALE_Y, 1)

    height = np.concatenate(symbols.height_scale(26000.0))
    x = symbols.SCALE_X + 0.4
    assert has_text(height, "26,5", x, symbols.SCALE_Y + 500 * symbols.HEIGHT_DEG_PER_FOOT)
    assert has_text(height, "25,5", x, symbols.SCALE_Y - 500 * symbols.HEIGHT_DEG_PER_FOOT)

    # Turning right brings higher headings in from the right. 356 degrees: north is ahead.
    heading = np.concatenate(symbols.heading_scale(353.0))
    y = symbols.HEADING_Y - 0.75
    assert has_text(heading, "00", 7 * symbols.HEADING_DEG_PER_DEG, y, 0.5)
    assert has_text(heading, "353", 0, y, 0.5)


def test_everything_fits_on_the_glass_and_stays_small(cockpit):
    edges = GlassEdges(cockpit.glass)
    rng = np.random.default_rng(1)
    for _ in range(300):
        readings = Readings(
            knots=rng.uniform(0, 1500), feet=rng.uniform(-2000, 70000), g=rng.uniform(-9, 12),
            heading_deg=rng.uniform(0, 360), most_g=rng.uniform(0, 12), mach=rng.uniform(0, 2.5),
        )  # fmt: skip
        points = symbols.on_glass(symbols.panel(readings))
        assert len(points) < 1200
        for x, y, z in points:
            assert edges.inside_by((x / y, z / y)) > 0


def test_impossible_values_do_not_break_the_scales():
    for value in (0.0, -1e9, 1e9):
        drawn = symbols.panel(Readings(value, value, 0.0, value, value, value))
        assert np.isfinite(drawn).all() and len(drawn) < 600


def test_the_scales_are_spaced_as_in_the_photographs():
    """A 100 knot step and a 1000 foot step both take 2.9 degrees; 10 degrees of heading 2.3."""
    assert symbols.SPEED_DEG_PER_KNOT * 100 == pytest.approx(2.9)
    assert symbols.HEIGHT_DEG_PER_FOOT * 1000 == pytest.approx(2.9)
    assert symbols.HEADING_DEG_PER_DEG * 10 == pytest.approx(2.3)
    upper, lower = symbols.SCALE_Y + 1.45, symbols.SCALE_Y - 1.45
    height = np.concatenate(symbols.height_scale(2000.0))
    assert has_text(height, "2,5", 3.7, upper) and has_text(height, "1,5", 3.7, lower)


def test_each_reading_stands_in_its_own_place(cockpit, make_frame, panel_texts):
    cockpit.show(make_frame(time_s=1.0, g=6.5))
    frame = make_frame(time_s=2.0, g=2.1, heading=70, pitch=5, roll=20, altitude=3048.0)
    # At sea level pressure, calibrated and true speed agree: Mach 0.5 is 330.7 knots.
    snapshot = replace(frame.snapshot, mach=0.5, dynamic_pressure_pa=0.7 * 101325 * 0.25)
    panel_texts.clear()
    cockpit.show(replace(frame, snapshot=snapshot))
    texts = [(text, x, y) for text, x, y, _ in panel_texts]

    def at(x_low, x_high, y_low, y_high):
        return [t for t, x, y in texts if x_low < x < x_high and y_low < y < y_high]

    assert at(-4, -3, -6.3, -6.1) == ["331"]
    assert at(3, 4, -6.3, -6.1) == ["10,000"]
    assert at(-0.1, 0.1, -10.5, -9) == ["070"]
    assert at(-4, -3, -3.4, -2.5) == ["2.1"]  # g, above the speed scale
    lines = sorted(((y, t) for t, x, y in texts if x < -4.5), reverse=True)
    assert [t for _, t in lines] == ["0.50", "6.5", "NAV"]  # Mach, highest g


def test_climb_bars_are_solid_and_dive_bars_dashed():
    def drawn_part(pitch):
        lines = symbols.bar_lines(pitch)
        level = lines[np.abs(lines[:, :, 1]).max(axis=1) < 1e-9]
        reach = 2 * (symbols.BAR_OUTER_DEG - symbols.BAR_INNER_DEG)
        return np.abs(level[:, 1, 0] - level[:, 0, 0]).sum() / reach

    assert drawn_part(20) == pytest.approx(1.0)
    assert 0.5 < drawn_part(-20) < 0.8


def test_every_bar_carries_its_own_number_also_past_the_vertical():
    points, numbers = symbols.ladder()
    ahead = points[:, 1] > 0
    for pitch in [*range(-85, 0, 5), *range(5, 90, 5)]:
        elevation = np.degrees(np.arcsin(numbers[:, 2] / np.linalg.norm(numbers[:, :3], axis=1)))
        near = abs(symbols.BAR_OUTER_DEG + 0.13)
        for side in (-1, 1):
            text = text_lines(str(abs(pitch)), side * near, 0, 0 if side > 0 else 1)
            wanted = symbols.on_ladder(text, pitch)
            chosen = (numbers[:, 3] > 0) & ahead & (abs(elevation - pitch) < 1)
            chosen &= points[:, 0] * side > 0
            assert np.allclose(points[chosen], wanted, atol=1e-6)
    # Someone who turns round sees exactly the same ladder.
    turned = points * (-1, -1, 1)
    order, turned_order = (np.lexsort(np.round(p, 6).T) for p in (points, turned))
    assert np.allclose(points[order], turned[turned_order], atol=1e-5)


def test_only_the_held_marker_has_a_cross(cockpit):
    free, held = (
        node.node().getGeom(0).getVertexData().getNumRows()
        for node in (cockpit.ui._hud._free, cockpit.ui._hud._held)
    )
    assert held == free + 4  # two more lines


def test_the_shown_speed_is_the_calibrated_one(cockpit, make_frame):
    frame = make_frame(speed=250.0, altitude=9000.0)
    snapshot = replace(frame.snapshot, mach=0.82, dynamic_pressure_pa=14600.0)
    cockpit.show(replace(frame, snapshot=snapshot))
    shown = cockpit.ui._hud._shown
    assert shown.knots == pytest.approx(calibrated_airspeed_knots(14600.0, 0.82))
    assert shown.knots < 330 < 250 * 3600 / 1852  # clearly not the true speed
    assert shown.feet == pytest.approx(9000 / 0.3048)


def test_highest_g_is_kept_until_the_flight_restarts(make_frame):
    most = MostG()
    shown = [
        most.update(make_frame(time_s=t, g=g).snapshot)
        for t, g in ((1, 1.0), (2, 6.5), (3, 2.0), (3, -1.0), (0, 1.0), (1, 1.2))
    ]
    assert shown == [1.0, 6.5, 6.5, 6.5, 1.0, 1.2]


def test_a_restart_forgets_the_old_values(cockpit, make_frame):
    hud = Hud(cockpit.glass)
    hud.update(make_frame(time_s=50.0, g=8.0).snapshot)
    hud.update(replace(make_frame(time_s=0.0).snapshot, load_factor_g=nan))
    hud.update(make_frame(time_s=0.1, g=1.1).snapshot)
    assert hud._shown.most_g == 1.1


# --- the marker at the edge of the glass ---


@pytest.mark.parametrize(
    ("alpha", "beta", "limited"),
    [(3, 0, False), (10.4, 0, False), (11.5, 0, True), (25, 0, True), (-4, 0, True), (5, 12, True),
     (5, -12, True), (100, 0, True), (180, 0, True), (90, 90, True)],
)  # fmt: skip
def test_the_marker_is_held_at_the_edge(cockpit, make_frame, alpha, beta, limited):
    hud = cockpit.ui._hud
    cockpit.show(make_frame(alpha=alpha, beta=beta))
    assert (hud._held.isHidden(), hud._free.isHidden()) == (not limited, limited)
    x, y, z = hud.marker.getPos()
    inside = hud._edges.inside_by((x / y, z / y))
    assert inside == pytest.approx(0.0157, abs=1e-4) if limited else inside > 0.0157
    if limited and abs(alpha) < 90:
        assert (x > 1) == (beta > 0) and (x < -1) == (beta < 0)


def test_the_marker_does_not_jump_when_it_reaches_the_edge(cockpit, make_frame):
    places = []
    for step in range(600):
        cockpit.show(make_frame(alpha=0.3 * step, beta=3.0))
        places.append(cockpit.ui._hud.marker.getPos())
    assert max((b - a).length() for a, b in zip(places, places[1:], strict=False)) < 2.0


# --- strange attitudes and broken values ---


def test_over_the_top_the_ladder_turns_without_a_jump(cockpit, make_frame):
    """A loop: pitch goes past straight up, so the bars must pass smoothly."""
    ladder = cockpit.ui._hud.ladder
    top = np.array([0.0, 0.0, 1.0])
    before = None
    for step in range(0, 181):
        pitch = step if step <= 90 else 180 - step
        roll, heading = (0.0, 0.0) if step <= 90 else (180.0, 180.0)
        cockpit.show(make_frame(pitch=pitch, roll=roll, heading=heading, alpha=0.0))
        matrix = np.array([list(ladder.getMat().getRow3(i)) for i in range(3)])
        assert np.allclose(matrix @ matrix.T, np.eye(3), atol=1e-5)
        zenith = top @ matrix
        if before is not None:
            assert np.linalg.norm(zenith - before) < 0.02
        before = zenith


def test_straight_up_keeps_the_last_compass_direction():
    aim = LadderAim()
    aim.axes(quaternion_from_euler(0, 0, radians(90)), (0.0, 0.0))
    _, ahead, up = aim.axes(quaternion_from_euler(0, radians(90), radians(90)), (0.0, 0.0))
    assert ahead == pytest.approx((0.0, 0.0, -1.0), abs=1e-6)  # level ahead is now below
    assert up == pytest.approx((0.0, 1.0, 0.0), abs=1e-6)


@pytest.mark.parametrize("bad", [nan, inf, -inf])
def test_broken_values_keep_the_last_good_picture(cockpit, make_frame, bad):
    frame = make_frame(roll=20, pitch=5)
    cockpit.show(frame)
    hud = cockpit.ui._hud
    good = hud._shown, hud.marker.getPos(), hud.ladder.getMat()
    broken_state = replace(
        frame.snapshot.state, velocity_body_mps=(bad, 0.0, 0.0), attitude=(bad, 0.0, 0.0, 0.0)
    )
    # fmt: off
    broken = replace(frame.snapshot, state=broken_state, mach=bad, dynamic_pressure_pa=bad,
                     load_factor_g=bad, altitude_m=bad, alpha_rad=bad, airspeed_mps=bad)
    # fmt: on
    cockpit.ui.update(replace(frame, snapshot=broken))
    assert (hud._shown, hud.marker.getPos(), hud.ladder.getMat()) == good
    assert all(isfinite(v) for v in hud.marker.getPos())


def test_broken_values_in_the_very_first_frame(make_frame):
    snapshot = make_frame().snapshot
    state = replace(snapshot.state, attitude=(0.0, 0.0, 0.0, 0.0), velocity_body_mps=(nan,) * 3)
    clean = GoodValues().clean(replace(snapshot, state=state, mach=nan))
    assert clean.state.attitude == (1.0, 0.0, 0.0, 0.0)
    assert (clean.mach, clean.state.velocity_body_mps) == (0.0, (0.0, 0.0, 0.0))


def test_at_rest_there_is_no_marker_and_the_ladder_follows_the_nose(cockpit, make_frame):
    cockpit.show(make_frame(speed=0.0, altitude=0.0))
    hud = cockpit.ui._hud
    assert hud._free.isHidden() and hud._held.isHidden()
    assert hud._shown.knots == 0.0 and hud._shown.feet == 0.0
    ahead = hud.ladder.getMat().getRow3(1)
    assert tuple(ahead) == pytest.approx((0.0, 1.0, 0.0), abs=1e-6)


def test_a_long_flight_adds_no_nodes(cockpit, make_frame):
    def count():
        return cockpit.ui.hud.findAllMatches("**").getNumPaths()

    cockpit.show(make_frame())
    start = count()
    for step in range(200):
        cockpit.show(make_frame(pitch=step % 60, roll=step, altitude=4000 + step))
    assert count() == start < 40
    assert cockpit.ui._hud._panel.getNumGeoms() == 1
