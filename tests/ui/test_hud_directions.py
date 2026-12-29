"""The HUD must agree with the world: both are compared as seen through the real camera.

The conversions between axes are written out again here, so that a mistake in the HUD's own
cannot hide itself.
"""

from math import atan2, cos, degrees, hypot, radians, sin

import numpy as np
import pytest
from panda3d.core import CardMaker, LPoint2f, LPoint3f

from f22sim.contracts.rotations import body_to_world
from f22sim.ui import symbols
from f22sim.ui.strokes import CHAR_ADVANCE_DEG, text_lines

ATTITUDES = {
    "level": dict(pitch=3),
    "right bank": dict(roll=30, pitch=4, heading=70),
    "left bank": dict(roll=-60, pitch=5, heading=200, alpha=5),
    "climb": dict(pitch=30, heading=300),
    "dive": dict(pitch=-40, roll=15, heading=130),
    "inverted": dict(roll=180, pitch=-4, heading=20, alpha=5),
    "sideslip": dict(pitch=5, alpha=5, beta=4),
    "sideslip in a bank": dict(roll=45, pitch=5, alpha=6, beta=-3, heading=90),
    "steep": dict(pitch=80, roll=100, heading=45),
}
each_attitude = pytest.mark.parametrize("attitude", ATTITUDES.values(), ids=ATTITUDES.keys())


def compass(base, node, point) -> tuple[float, float]:
    """(degrees above the horizon, compass heading) in the drawn world, seen from the camera."""
    x, y, z = base.render.getRelativePoint(node, LPoint3f(*map(float, point))) - base.camera.getPos(
        base.render
    )  # east, north, up
    return degrees(atan2(z, hypot(x, y))), degrees(atan2(x, y)) % 360


def pixel(base, node, point) -> tuple[float, float]:
    """Where a point of this node is on the screen: from the left and from the top."""
    place = LPoint2f()
    base.camLens.project(base.cam.getRelativePoint(node, LPoint3f(*map(float, point))), place)
    return (place.x + 1) / 2 * base.win.getXSize(), (1 - place.y) / 2 * base.win.getYSize()


def far_away(base, above_deg, heading_deg):
    """A point of the world in this direction from the camera."""
    e, h = radians(above_deg), radians(heading_deg)
    ray = LPoint3f(cos(e) * sin(h), cos(e) * cos(h), sin(e)) * 1000.0
    return ray + base.camera.getPos(base.render)


def turn(a, b):
    return (a - b + 180) % 360 - 180


@each_attitude
@pytest.mark.parametrize("glance", [(0, -17.5), (-25, -10)])
def test_the_horizon_and_the_bars_lie_at_their_true_height(cockpit, make_frame, attitude, glance):
    cockpit.look_at(glance)
    cockpit.show(make_frame(**attitude))
    for bar in (0, 5, 25, 60, 85, -5, -10, -45):
        points = symbols.bar_lines(bar).reshape(-1, 2)
        ends = [p for p in points if abs(p[1]) < 1e-9 and abs(p[0]) < 2.2]  # not tabs or digits
        assert len(ends) >= 2
        for right, _ in ends:
            point = symbols.on_ladder(np.array([[right, 0.0]]), bar)[0]
            above, _ = compass(cockpit.base, cockpit.seen("ladder"), point)
            # A bar is a straight line, so its ends sink a little near straight up.
            assert above == pytest.approx(bar, abs=0.15 if abs(bar) < 80 else 0.5)


@each_attitude
def test_the_marker_shows_where_the_aircraft_goes(cockpit, make_frame, attitude):
    frame = make_frame(**attitude)
    cockpit.show(frame)
    n, e, d = body_to_world(frame.snapshot.state.attitude, frame.snapshot.state.velocity_body_mps)
    above, heading = compass(cockpit.base, cockpit.seen("flight_path_marker"), (0, 0, 0))
    assert above == pytest.approx(degrees(atan2(-d, hypot(n, e))), abs=0.02)
    assert turn(heading, degrees(atan2(e, n))) * cos(radians(above)) == pytest.approx(0, abs=0.02)
    # The ladder is centred on it: every bar's middle has the same compass heading.
    point = symbols.on_ladder(np.array([[0.0, 0.0]]), 10)[0]
    _, middle = compass(cockpit.base, cockpit.seen("ladder"), point)
    assert abs(turn(middle, heading)) < 0.05


@pytest.mark.parametrize(
    ("attitude", "where"),
    [
        (dict(alpha=6, beta=0), (0, 1)),  # the nose points above the path: marker lower
        (dict(alpha=-1, beta=0), (0, -1)),
        (dict(alpha=0, beta=4), (1, 0)),  # moving to the right of the nose
        (dict(alpha=0, beta=-4), (-1, 0)),
    ],
)
def test_the_marker_is_on_the_right_side_of_the_gun_cross(cockpit, make_frame, attitude, where):
    cockpit.look_at((0, 0))
    cockpit.show(make_frame(**attitude))
    x, y = pixel(cockpit.base, cockpit.seen("flight_path_marker"), (0, 0, 0))
    cross_x, cross_y = pixel(cockpit.base, cockpit.ui.hud, (0, 100, 0))
    for moved, expected in ((x - cross_x, where[0]), (y - cross_y, where[1])):
        assert moved * expected > 15 if expected else abs(moved) < 1


@pytest.mark.parametrize(("roll", "lower_end"), [(30, -1), (-30, 1)])
def test_in_a_bank_the_horizon_leans_the_other_way(cockpit, make_frame, roll, lower_end):
    """Right wing down: the horizon falls away to the left."""
    cockpit.look_at((0, 0))  # looking down would make the angle look different
    cockpit.show(make_frame(roll=roll, pitch=3))
    ladder = cockpit.seen("ladder")
    (x1, y1), (x2, y2) = (
        pixel(cockpit.base, ladder, symbols.on_ladder(np.array([[side * 5.0, 0]]), 0)[0])
        for side in (-1, 1)
    )
    assert x1 < x2
    lean = degrees(atan2(y2 - y1, x2 - x1))  # positive: the right end is lower
    assert lean == pytest.approx(lower_end * 30, abs=0.5)


# --- in the drawn picture ---


@pytest.mark.parametrize(
    "attitude",
    [dict(pitch=3), dict(roll=40, pitch=4), dict(roll=-60, pitch=3), dict(roll=180, pitch=-5),
     dict(pitch=-1, roll=20, alpha=1), dict(pitch=5, alpha=6)],
    ids=str,
)  # fmt: skip
def test_drawn_symbols_match_the_drawn_land_and_sky(cockpit, make_frame, attitude):
    base, hud = cockpit.base, cockpit.ui.hud
    cockpit.look_at((0, 0))
    cockpit.show(make_frame(altitude=40.0, **attitude))
    with_hud = cockpit.picture()
    hud.hide()
    without = cockpit.picture()
    hud.show()

    _, ahead = compass(base, hud, (0, 100, 0))
    land, sky = [], []
    # Beside the glass: land just below the horizon, sky just above it.
    for side in range(-30, 31):
        for above, colours in ((-1.5, land), (1.5, sky)):
            target = far_away(base, above, ahead + side)
            x, y, z = hud.getRelativePoint(base.render, target)
            if (abs(x / y) > 0.14 or z / y > 0.1) and z / y > -0.12:  # past the cockpit's parts
                column, row = (round(v) for v in pixel(base, base.render, target))
                if 0 <= row < 720 and 0 <= column < 1280:
                    colours.append(without[row, column])
    assert min(len(land), len(sky)) > 8
    # Trees are dark and the sky is hazy, so compare the averages.
    land, sky = np.mean(land, axis=0), np.mean(sky, axis=0)
    assert land[1] > land[2] + 10, "no green land below the horizon"
    assert sky[2] > sky[1] + 10, "no blue sky above the horizon"

    # Inside the glass: green light all along the same horizon.
    added = with_hud - without
    light = 0
    checked = 0
    _, path = compass(base, cockpit.seen("flight_path_marker"), (0, 0, 0))
    for side in np.linspace(-4, 4, 41):
        if abs(side) < 1.2:
            continue  # the gap around the marker
        target = far_away(base, 0.0, path + side)
        x, _, z = place = hud.getRelativePoint(base.render, target)
        flat = (x / place.y, z / place.y)
        if cockpit.ui._hud._edges.inside_by(flat) < 0.01 or any(
            a - 0.004 < flat[0] < c + 0.004 and b - 0.004 < flat[1] < d + 0.004
            for a, b, c, d in np.tan(np.radians(symbols.KEPT_FREE))
        ):
            continue
        x, y = (round(v) for v in pixel(base, base.render, target))
        patch = added[y - 1 : y + 2, x - 1 : x + 2]
        checked += 1
        light += (patch[..., 1] - patch[..., 0]).max() > 40
    assert checked > 8
    assert light >= 0.95 * checked


def test_nothing_is_drawn_outside_the_glass(cockpit, make_frame):
    base, hud = cockpit.base, cockpit.ui.hud
    for attitude in (dict(pitch=3), dict(roll=60, pitch=5), dict(pitch=20, alpha=25, beta=12)):
        cockpit.show(make_frame(**attitude))
        corners = [pixel(base, hud, c) for c in cockpit.ui._hud._edges.corners]
        with_hud = cockpit.picture()
        hud.hide()
        changed = np.abs(with_hud - cockpit.picture()).max(axis=2) > 12
        hud.show()
        rows, columns = np.nonzero(changed)
        assert len(rows) > 1500
        # Order: lower left, lower right, upper right, upper left; rows count downwards.
        for (x1, y1), (x2, y2) in zip(corners, corners[1:] + corners[:1], strict=True):
            length = hypot(x2 - x1, y2 - y1)
            outside = ((rows - y1) * (x2 - x1) - (columns - x1) * (y2 - y1)) / length
            assert outside.max() < 3.5  # half a line's width, and its soft edge


def test_hills_and_clouds_do_not_hide_the_symbols(cockpit, make_frame):
    cockpit.show(make_frame(pitch=3))
    maker = CardMaker("hill")
    maker.setFrame(-60, 60, -60, 60)
    hill = cockpit.ui.hud.getParent().attachNewNode(maker.generate())
    hill.setPos(0, 40, 0)  # nearer than the symbols
    hill.setColor(0.2, 0.2, 0.2, 1)
    picture = cockpit.picture()
    hill.removeNode()
    assert picture[60:260, 520:760, 1].max() > 200
    assert ((picture[..., 1] > 180) & (picture[..., 0] < 100)).sum() > 1000


@pytest.mark.parametrize("glance", [(155, -5), (-155, -5), (180, 5), (100, 0)])
def test_the_hud_is_only_seen_ahead(cockpit, make_frame, glance):
    cockpit.look_at(glance)
    cockpit.show(make_frame(pitch=0, alpha=4))
    with_hud = cockpit.picture()
    cockpit.ui.hud.hide()
    without = cockpit.picture()
    cockpit.ui.hud.show()
    assert np.abs(with_hud - without).max() < 3


# --- ladder numbers ---


@pytest.fixture
def ladder_alone(cockpit):
    """Only the pitch ladder, large and on black."""
    base, hud = cockpit.base, cockpit.ui._hud
    home, others = hud.node.getParent(), [hud.symbols.find("panel"), hud.marker]
    hud.node.reparentTo(base.render)
    cockpit.world.root.hide()
    base.aspect2d.hide()
    for node in others:
        node.hide()
    base.setBackgroundColor(0, 0, 0)
    base.camera.setPosHpr(0, 0, 0, 0, -4.65, 0)
    fov = base.camLens.getHfov()
    base.camLens.setFov(27)
    yield hud
    base.camLens.setFov(fov)
    for node in others:
        node.show()
    cockpit.world.root.show()
    base.aspect2d.show()
    hud.node.reparentTo(home)


def along(lines, step=0.03):
    """Points along drawn lines, in degrees."""
    parts = [
        a + (b - a) * np.linspace(0, 1, max(2, round(np.hypot(*(b - a)) / step)))[:, None]
        for a, b in lines
    ]
    return np.concatenate(parts)


def test_a_ladder_number_is_shown_whole_or_not_at_all(
    cockpit, ladder_alone, make_frame, panel_texts
):
    """The picture itself is checked, digit by digit, in many attitudes and all banks."""
    base, hud = cockpit.base, ladder_alone
    rng = np.random.default_rng(3)
    attitudes = [
        dict(pitch=20.8, alpha=5, heading=47), dict(pitch=18.3, alpha=3, g=1.2),
        dict(pitch=-30, alpha=3, heading=200), dict(roll=180, pitch=-83, alpha=3, g=-1.0),
    ]  # fmt: skip
    for i in range(140):
        attitudes.append(dict(
            roll=0 if i % 3 == 0 else rng.uniform(-180, 180), pitch=rng.uniform(-89, 89),
            heading=rng.uniform(0, 360), alpha=rng.uniform(-3, 14), beta=rng.uniform(-3, 3),
            g=rng.uniform(-3, 9), speed=rng.uniform(60, 400), altitude=rng.uniform(0, 15000),
        ))  # fmt: skip
    frames_with_a_number = whole = 0
    for attitude in attitudes:
        panel_texts.clear()
        hud.update(make_frame(**attitude).snapshot)
        fixed = along(np.concatenate([lines for *_, lines in panel_texts]))
        upright = along([np.array([[0, symbols.HEADING_Y + 0.15], [0, symbols.HEADING_Y + 0.65]])])
        fixed = np.concatenate([fixed, upright])
        lit = cockpit.picture()[..., 1] > 110
        lit = np.pad(lit, 1)
        lit = np.any([np.roll(lit, (i, j), (0, 1)) for i in (-1, 0, 1) for j in (-1, 0, 1)], axis=0)
        lit = lit[1:-1, 1:-1]

        def places(points):
            """Degrees on the glass, and pixels, of points of the ladder; None if behind."""
            turn = np.array([list(hud.ladder.getMat().getRow3(i)) for i in range(3)])
            x, y, z = (points @ turn).T
            if y.min() <= 0:
                return None
            flat = np.degrees(np.arctan(np.stack([x / y, z / y], axis=1)))
            corner = [pixel(base, base.render, p) for p in points @ turn]
            return flat, np.round(corner).astype(int)

        found = 0
        for pitch in [*range(-85, 0, 5), *range(5, 90, 5)]:
            for over in (False, True):
                middle = places(symbols.on_ladder(np.zeros((1, 2)), pitch, over))
                if middle is None or np.abs(middle[0]).max() > 20:
                    continue
                for side, half, _ in symbols.bar_numbers(pitch):
                    parts, flats = [], []
                    for i, digit in enumerate(str(abs(pitch))):
                        strokes = text_lines(digit, side - half + i * CHAR_ADVANCE_DEG, 0)
                        seen = places(symbols.on_ladder(along(strokes, 0.06), pitch, over))
                        flat, spots = seen
                        on = (spots >= 0).all(axis=1) & (spots < (1280, 720)).all(axis=1)
                        parts.append(lit[spots[on, 1], spots[on, 0]].sum() / len(spots))
                        flats.append(flat)
                    assert min(parts) > 0.9 or max(parts) < 0.35, (attitude, pitch, parts)
                    if min(parts) > 0.9:
                        found += 1
                        gap = np.concatenate(flats)[:, None] - fixed[None]
                        assert np.hypot(*gap.T).min() > 0.1, (attitude, pitch)
        whole += found
        frames_with_a_number += found > 0

        # Its lines stay out of the places kept free for the other numbers.
        for left, bottom, right, top in symbols.KEPT_FREE:
            (x1, y1), (x2, y2) = (
                pixel(base, base.render, (np.tan(radians(x)), 1, np.tan(radians(z))))
                for x, z in ((left, top), (right, bottom))
            )
            assert not lit[round(y1) + 4 : round(y2) - 4, round(x1) + 4 : round(x2) - 4].any()
    assert frames_with_a_number > 0.9 * len(attitudes)  # hiding them all would be easy
    assert whole > 2 * len(attitudes)
