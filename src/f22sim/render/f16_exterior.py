"""An early F-16A (the version with the small tail), seen from outside.

Where every size comes from is explained in F16_EXTERIOR.md. In short:
- published: overall sizes, wing plan, nose, and the edge of the strakes
- scaled: read from public three-view drawings, good to a few centimetres
- estimated: everything else, by eye from photographs

All shapes are in inches in the aircraft's own drawing axes (see skin.py), so they can
be compared directly with the sources. `at()` converts them to the model's axes: metres,
x right, y forward, z up, with the centre of gravity at zero.
"""

from math import cos, isfinite, pi, radians, sin, tan

import numpy as np
from panda3d.core import LVector3f, NodePath, TransparencyAttrib

from f22sim.contracts import AircraftState
from f22sim.render.aircraft import HingedModel, add_glow
from f22sim.render.f16_paint import (
    BODY,
    FIN,
    FLAME_FRAGMENT,
    GLASS_FRAGMENT,
    PAINT_FRAGMENT,
    PAINT_VERTEX,
    PETALS,
    PLAIN,
    WING,
)
from f22sim.render.mesh import Point
from f22sim.render.shaders import make_shader
from f22sim.render.skin import SkinBuilder, gentle_interpolation, smooth_curve

INCH_M = 0.0254

# --- published ---
LENGTH_M = 15.09  # with the nose probe. NASA TP-1538, figure 2
SPAN_M = 9.45  # over the wing tip launchers. NASA TP-1538, figure 2
LENGTH_WITHOUT_PROBE_M = 14.52  # 47 ft 8 in. US Navy fact file, F-16A/B
_WING_HALF_SPAN = 180.0  # 30 ft span. NASA TP-1538, table I
_WING_ROOT_CHORD = 195.6  # on the centre line: from 300 sq ft and taper ratio 0.227
_WING_SWEEP = tan(radians(40.0))  # NASA CR-3053, figure 6 (wing W25)
MEAN_CHORD = 11.32 * 12  # NASA TP-1538, table I
CENTRE_OF_GRAVITY_CHORD_FRACTION = 0.35  # NASA TP-1538, table I

# --- where the wing sits, and so the centre of gravity ---
# NASA's drawings give the nose cone's tip as station -5 (CR-3053, figure 21), and the
# wing's back edge as about station 409 (read from the graph in figure 6, to about 1 in).
_WING_BACK = 409.0 + 5.0
_WING_FRONT = _WING_BACK - _WING_ROOT_CHORD  # on the centre line
# The front of the mean chord lies where a straight wing of this taper has that chord.
_MEAN_CHORD_BL = (_WING_ROOT_CHORD - MEAN_CHORD) / _WING_SWEEP
CG_S = _WING_FRONT + _MEAN_CHORD_BL * _WING_SWEEP + CENTRE_OF_GRAVITY_CHORD_FRACTION * MEAN_CHORD
CG_WL = 91.0  # estimated: level with the wing


def at(bl: float, s: float, wl: float) -> Point:
    """Drawing axes in inches to model axes in metres."""
    return (bl * INCH_M, (CG_S - s) * INCH_M, (wl - CG_WL) * INCH_M)


def _to_model(points: np.ndarray) -> np.ndarray:
    points = np.asarray(points, dtype=float)
    return (points * (1, -1, 1) + (0, CG_S, -CG_WL)) * INCH_M


# The pilot's eyes. Estimated: far enough under the canopy for a helmet, and high enough to
# look about 15 degrees down over the nose. The view down over the side then comes out as
# 44 degrees; pilots quote about 15 and 40. The place is 3.89 m back from the tip of the
# nose cone, 4.39 m ahead of the centre of gravity and 0.93 m above it.
PILOT_EYE = at(0.0, 153.0, 127.8)

# --- the body ---
# Each row of points runs over the right half of the body, from the top centre line to
# the strake's edge. Each point is (BL, WL). Scaled from the drawings, except that the
# nose (to s = 90) and the edge line follow NASA CR-3053, figures 21 and 19.
_STRAKE_START = 99.5  # NASA CR-3053, table 1, strake Z120: "F-16A production strake"
_CANOPY_START, _CANOPY_END = 96.0, 228.0
_DECK_START = 186.0  # the deck behind the pilot's seat
_TAPER_START = 194.0  # from here the canopy narrows to a point (from photographs)

# s, half width, WL of the widest point, top, bottom
_NOSE = [
    (0.0, 0.55, 83.25, 83.8, 82.7),
    (1.5, 1.5, 83.3, 84.9, 81.9),
    (6.0, 3.9, 83.6, 87.0, 81.1),
    (20.0, 9.5, 85.3, 92.4, 79.8),
    (45.0, 15.9, 88.6, 101.4, 78.2),
    (70.0, 19.8, 91.2, 108.2, 77.9),
    (90.5, 21.9, 92.3, 112.6, 78.8),
]
_NOSE_ANGLES_ABOVE = np.radians([90, 72, 54, 38, 24, 11, 0])
# Towards the windscreen, the middle points move together to its front corner.
_NOSE_ANGLES_LAST = np.radians([90, 87, 82, 56, 35, 16, 0])
_NOSE_ANGLES_BELOW = np.radians([0, -14, -34, -62, -90])

_UPPER = [
    (96, (0, 113), (0.4, 113), (0.8, 113), (13.1, 109.3), (18.8, 104.2), (22.1, 97.7),
     (23.2, 91.4)),
    (99.5, (0, 109), (5, 109.4), (6.8, 111.4), (14.2, 108.6), (19.4, 103.7), (22.6, 97.3),
     (24.1, 91.3)),
    (104, (0, 101), (9.5, 102), (10.8, 110.4), (16, 107.6), (20.9, 102.5), (23.8, 96.3),
     (25.2, 91.3)),
    (112, (0, 99), (11.5, 101), (13.4, 110.1), (18.6, 106.4), (22.7, 100.5), (25.4, 94.8),
     (26.5, 91.2)),
    (130, (0, 98), (13.4, 101), (15.4, 110.9), (20.5, 106), (24.5, 100), (27.3, 94.5),
     (28.6, 91.1)),
    (150, (0, 98), (13.9, 101), (15.9, 112.2), (21.5, 106.2), (25.7, 99.7), (28.7, 94.2),
     (30.3, 91)),
    (170, (0, 100), (13.4, 103), (15.4, 114), (21.6, 107.2), (26.7, 99.9), (31, 94.1), (33.3, 91)),
    (186, (0, 113), (9, 114), (13.3, 116.2), (20.5, 108.8), (26.7, 101.2), (32.4, 95), (36.2, 91)),
    (205, (0, 121), (6, 121), (10, 120.2), (18.8, 112.6), (26.6, 103.6), (34.6, 95.5), (40.8, 91)),
    (228, (0, 126), (3.6, 125.8), (7.6, 124.6), (18, 115.4), (27.8, 105), (38.4, 96.2),
     (47.6, 91)),
    (247, (0, 124.4), (5.2, 124), (10.4, 121.8), (19.8, 114.4), (29.8, 104.8), (41, 96.6),
     (52, 91)),
    (264, (0, 123), (6.2, 122.6), (12.2, 120.2), (21, 113.8), (31, 104.4), (42.6, 97),
     (54, 91)),
    (300, (0, 121), (8, 120.7), (15, 118.3), (22.8, 112.2), (32.3, 103.9), (43.6, 97.2),
     (54, 91.5)),
    (345, (0, 120), (9, 119.7), (16.5, 117), (24, 110.5), (32, 102.7), (41.5, 97.4), (52, 91)),
    (380, (0, 119.8), (9.5, 119.3), (17, 116.5), (24.4, 110), (30.8, 102.7), (36.4, 98.4),
     (41, 95)),
    (414, (0, 119.6), (9.5, 119), (17, 116), (24, 109.8), (28.8, 102.8), (34.6, 97.8), (41, 95)),
    (460, (0, 118.5), (9.5, 117.5), (17, 114), (23.5, 107), (26.8, 100.6), (33, 95.9), (41, 94)),
    (511, (0, 116.2), (9.7, 114.3), (17.5, 109), (23, 101.2), (25.2, 95.2), (33, 93.7), (41, 93)),
]  # fmt: skip
# From the edge to the bottom centre line, without the air intake and engine tunnel.
_LOWER = [
    (96, (23.2, 91.4), (22.4, 86.4), (18.8, 81.8), (10.4, 79.5), (0, 78.9)),
    (112, (26.5, 91.2), (24.8, 87), (19.5, 82), (10, 79.8), (0, 79.2)),
    (130, (28.6, 91.1), (25.5, 87), (19.5, 82.2), (10, 80), (0, 79.4)),
    (160, (31.6, 91), (26.4, 87), (20, 82.4), (10, 80.2), (0, 79.8)),
    (200, (39.5, 91), (30, 86.5), (21, 83.5), (10, 82), (0, 81.5)),
    (264, (54, 91), (40, 86), (28, 83.5), (14, 83), (0, 83)),
    (345, (52, 91), (41, 85.5), (30, 82.5), (14, 82), (0, 82)),
    (380, (41, 87), (35.5, 85.5), (28, 84), (14, 83), (0, 83)),
    (414, (41, 87), (34.5, 86), (26, 85), (14, 85), (0, 85)),
    (511, (41, 89), (34, 88.3), (25, 87), (14, 87), (0, 87)),
]
# The air intake, and behind it the tunnel holding the engine: top centre to bottom centre.
_MOUTH_S = 161.0
_TUNNEL = [
    (161, (0, 75.6), (14, 76.2), (24.6, 78), (28.8, 73.6), (28.4, 65.2), (20.6, 57.8), (0, 54.8)),
    (200, (0, 80), (15, 81), (26, 84), (29.6, 76), (29.3, 66), (21.5, 57.8), (0, 54.8)),
    (264, (0, 84), (15, 84), (28, 86), (30, 77), (29.5, 67), (22, 58.6), (0, 55.6)),
    (340, (0, 86), (15, 86), (28.5, 87), (30, 78), (29.3, 68), (22, 60.3), (0, 57.4)),
    (400, (0, 88), (15, 88), (29, 88.5), (29.2, 78.5), (27.8, 69.5), (21, 62.5), (0, 59.6)),
    (450, (0, 90), (15, 90), (27.6, 90), (27.4, 80.5), (24.9, 72), (18, 65.5), (0, 62.6)),
    (511, (0, 91), (15, 91), (25.2, 91), (23.8, 82.6), (20, 75.7), (13.4, 69.7), (0, 65.8)),
]  # fmt: skip

_ENGINE_WL = 91.0  # height of the engine's centre line at the back
_NOZZLE_HINGE_S, _NOZZLE_END_S = 530.0, 559.0
_NOZZLE_HINGE_R = 21.6
NOZZLE_CLOSED_R, NOZZLE_OPEN_R = 13.0, 18.5  # estimated from photographs

_FRAME = (0.21, 0.22, 0.235, 0.2)
_INTERIOR = (0.05, 0.053, 0.058, 0.05)
_DUCT = (0.25, 0.26, 0.265, 0.05)
_DARK = (0.015, 0.015, 0.018, 0.0)
_STEEL = (0.23, 0.225, 0.22, 0.7)
_SEAT = (0.10, 0.105, 0.10, 0.05)
_CUSHION = (0.17, 0.165, 0.13, 0.02)
_SUIT = (0.25, 0.28, 0.19, 0.03)
_HARNESS = (0.09, 0.095, 0.08, 0.05)
_ARCH = (0.075, 0.08, 0.085, 0.3)
_HELMET = (0.52, 0.53, 0.53, 0.4)
_VISOR = (0.03, 0.03, 0.04, 1.0)


def _table(rows) -> tuple[np.ndarray, np.ndarray]:
    return np.array([row[0] for row in rows], float), np.array([row[1:] for row in rows], float)


def _nose_outline(angles: np.ndarray, last_angles: np.ndarray) -> list[tuple]:
    """The nose has nearly oval sections, so a few numbers describe each one."""
    rows = []
    first_angles = angles
    for s, half, wide, top, bottom in _NOSE:
        angles = first_angles + (last_angles - first_angles) * max(s - 20, 0) / 70.5
        heights = np.where(angles >= 0, top - wide, wide - bottom)
        points = np.column_stack([half * np.cos(angles), wide + heights * np.sin(angles)])
        rows.append((s, *map(tuple, points)))
    return rows


_UPPER_S, _UPPER_POINTS = _table(_nose_outline(_NOSE_ANGLES_ABOVE, _NOSE_ANGLES_LAST) + _UPPER)
_LOWER_S, _LOWER_POINTS = _table(_nose_outline(_NOSE_ANGLES_BELOW, _NOSE_ANGLES_BELOW) + _LOWER)
_TUNNEL_S, _TUNNEL_POINTS = _table(_TUNNEL)
_SILL = 2  # the third point of a row is the canopy's lower edge, beside the pilot


def _controls(s: np.ndarray, stations: np.ndarray, points: np.ndarray) -> np.ndarray:
    return gentle_interpolation(s, stations, points).reshape(len(s), -1, 2)


def _sections(s: np.ndarray, outlines: list[np.ndarray]) -> np.ndarray:
    """Join outlines (rows of BL, WL) into a grid of (BL, s, WL)."""
    rows = np.stack(outlines)
    stations = np.broadcast_to(s[:, None], rows.shape[:2])
    return np.stack([rows[..., 0], stations, rows[..., 1]], axis=-1)


def _mirrored(grid: np.ndarray) -> np.ndarray:
    return grid * (-1, 1, 1)


def _both_sides(half: np.ndarray) -> np.ndarray:
    """Continue a half outline, which ends on the centre line, over the other side."""
    return np.concatenate([half, _mirrored(half)[:, ::-1][:, 1:]], axis=1)


def _straight(points: np.ndarray, steps: int) -> np.ndarray:
    where = np.arange(len(points))
    fine = np.linspace(0, len(points) - 1, (len(points) - 1) * steps + 1)
    return np.column_stack([np.interp(fine, where, column) for column in points.T])


def _stations(*parts: tuple[float, float, int]) -> np.ndarray:
    return np.unique(np.concatenate([np.linspace(*part) for part in parts]))


def _upper_curve(s: float, above: np.ndarray, after, steps: int) -> np.ndarray:
    """Half an outline of the body, from the top centre line to the edge, with `steps`
    pieces between each two points. Beside the pilot, it follows the open cockpit's floor."""
    if s < _CANOPY_START or s >= _CANOPY_END:
        return smooth_curve(above, steps, before=above[1] * (-1, 1), after=after)
    # Behind the pilot, the floor changes gradually into the smooth back of the body.
    smooth = np.clip((s - _DECK_START) / (_CANOPY_END - _DECK_START), 0, 1)
    sill, beside = above[_SILL], above[_SILL + 1]
    floor = _straight(above[: _SILL + 1], steps)
    rounded = smooth_curve(above[: _SILL + 1], steps, before=above[1] * (-1, 1), after=beside)
    before = (2 * sill - beside) * (1 - smooth) + above[1] * smooth
    side = smooth_curve(above[_SILL:], steps, before=before, after=after)
    return np.vstack([floor * (1 - smooth) + rounded * smooth, side[1:]])


def _split_at_opening(s: float, curve: np.ndarray, steps: int) -> tuple[np.ndarray, np.ndarray]:
    """Divide half an outline at the canopy's lower edge: what is under the glass, and the
    outside. Towards the back the glass narrows to a point; behind it all is outside."""
    narrow = np.clip((s - _TAPER_START) / (_CANOPY_END - _TAPER_START), 0, 1) ** 1.7
    where = np.arange(len(curve)) / steps
    edge = _SILL * (1 - narrow)

    def between(start, end, count):
        at_ = np.linspace(start, end, count)
        return np.column_stack([np.interp(at_, where, column) for column in curve.T])

    return between(0, edge, 9), between(edge, where[-1], 25)


def _opening(s: np.ndarray) -> np.ndarray:
    """The canopy's lower edge on the right side: (half width, WL) at each station."""
    rows = _controls(s, _UPPER_S, _UPPER_POINTS)
    steps = 12
    return np.array([
        _split_at_opening(station, _upper_curve(station, row, None, steps), steps)[1][0]
        for station, row in zip(s, rows, strict=True)
    ])  # fmt: skip


_BODY_S = np.unique(np.append(
    np.array([0, 0.5, 1.5, 3.5, 7, 12, 19, 28, 38, 49, 60, 70, 80, 90.5, 92, 93.5, 95, 96]),
    _stations((96, 112, 8), (112, _DECK_START, 10), (_DECK_START, 228, 12), (228, 345, 13),
              (345, 380, 6), (380, 511, 10)),
))  # fmt: skip


def cockpit_edge() -> list[Point]:
    """The right edge of the open cockpit, from the windscreen to the deck behind the seat, at
    exactly the corners of the body's skin. Model axes, so a cockpit can join on to it."""
    s = _BODY_S[(_BODY_S >= _CANOPY_START) & (_BODY_S <= _DECK_START)]
    return [at(half, station, wl) for station, (half, wl) in zip(s, _opening(s), strict=True)]


def _add_body(body: SkinBuilder, cockpit: SkinBuilder) -> None:
    s = _BODY_S
    upper = _controls(s, _UPPER_S, _UPPER_POINTS)
    lower = _controls(s, _LOWER_S, _LOWER_POINTS)
    decks, sides, belly = [], [], []
    for station, above, below in zip(s, upper, lower, strict=True):
        strake = station > s[s <= _STRAKE_START][-1]
        if station <= 345:  # further back, the body has a flat side here
            below[0] = above[-1]
        # The nose is round at its sides, but a strake has a sharp edge.
        after = None if strake else below[1]
        before_below = None if strake else above[-2]
        curve = _upper_curve(station, above, after, 12)
        deck, side = _split_at_opening(station, curve, 12)
        decks.append(deck)
        sides.append(side)
        belly.append(smooth_curve(below, 4, before=before_below, after=below[-2] * (-1, 1)))
    decks, sides, belly = (_sections(s, part) for part in (decks, sides, belly))
    middle = np.column_stack([np.zeros_like(s), s, np.full_like(s, 88.0)])
    middle[:, 2] = np.interp(s, (0, 45, 96), (83.25, 88, 92))

    # The floor beside the pilot, with all that stands on it, is a separate part: the
    # cockpit view brings its own. The deck behind his seat always stays.
    front = s <= _CANOPY_START
    around = (s >= _CANOPY_START) & (s <= _DECK_START)
    behind_seat = (s >= _DECK_START) & (s <= _CANOPY_END)
    deck = np.concatenate([_mirrored(decks)[:, ::-1], decks[:, 1:]], axis=1)
    first = body.count
    body.grid(deck[front], middle[front], BODY)
    nose = s <= _STRAKE_START
    behind_nose = s >= s[nose][-1]
    turns = (lambda grid: grid), _mirrored
    for turn in turns:
        # Around the nose, one sheet from the shoulder to the bottom keeps the side round.
        whole = np.concatenate([turn(sides), turn(belly)[:, 1:]], axis=1)
        body.grid(whole[nose], middle[nose], BODY)
        body.grid(turn(sides)[behind_nose], middle[behind_nose] - (0, 0, 20), BODY)
    body.join_smoothly(first)
    for turn in turns:
        body.grid(turn(belly)[behind_nose], middle[behind_nose] + (0, 0, 20), BODY)
        edge = np.stack([turn(sides)[:, -1], turn(belly)[:, 0]], axis=1)[behind_nose]
        body.grid(edge, middle[behind_nose], BODY)
    cockpit.grid(deck[around], middle[around] - (0, 0, 40), PLAIN, _INTERIOR)
    body.grid(deck[behind_seat], middle[behind_seat] - (0, 0, 40), PLAIN, _INTERIOR)

    # The body is only a skin. From the pilot's seat you must not look through it: line the
    # space around him, and close it in front of his feet and behind his seat.
    for turn in turns:
        skin = np.concatenate([turn(sides), turn(belly)], axis=1)[around]
        body.grid(skin, middle[around], PLAIN, _INTERIOR, seen_from_inside=True)
    rings = np.concatenate([deck, _ring_below(sides, belly)], axis=1)
    for station, behind, colour in (
        (_CANOPY_START, -30, _INTERIOR), (_DECK_START, 30, _INTERIOR), (s[-1], -30, _FRAME),
    ):  # fmt: skip
        ring = rings[s == station][0]
        centre = np.broadcast_to((0.0, station, 91.0), ring.shape)
        body.grid(np.stack([ring, centre]), (0, station + behind, 91), PLAIN, colour)


def _ring_below(sides: np.ndarray, belly: np.ndarray) -> np.ndarray:
    """From the right end of the deck, around below the body, back to the deck's left end."""
    right = np.concatenate([sides[:, 1:], belly], axis=1)
    left = _mirrored(right)[:, ::-1][:, 1:]
    return np.concatenate([right, left, _mirrored(sides)[:, :1]], axis=1)


def _add_tunnel(body: SkinBuilder) -> None:
    """The air intake under the pilot, and the bulge behind it that holds the engine."""
    steps = 4
    s = _stations((161, 200, 9), (200, 511, 20))
    outlines = []
    for points in _controls(s, _TUNNEL_S, _TUNNEL_POINTS):
        outlines.append(
            smooth_curve(points, steps, before=points[1] * (-1, 1), after=points[-2] * (-1, 1))
        )
    grid = _both_sides(_sections(s, outlines))
    # The mouth slants: its lower lip is further back than the top.
    slant = np.clip((78.0 - grid[..., 2]) / 23.0, 0, 1) * 7.0
    grid[..., 1] += slant * np.clip((200.0 - s) / 39.0, 0, 1)[:, None]
    middle = np.column_stack([np.zeros_like(s), s, np.full_like(s, 72.0)])
    body.grid(grid, middle, BODY)

    # The lip, then the duct going up and back into the dark towards the engine.
    lip = grid[0]
    centre = np.array([0.0, 164.0, 66.6])
    # From the shape of the mouth to a circle, which is how an engine needs it.
    around = np.arctan2(lip[:, 0], lip[:, 2] - centre[2])
    circle = np.column_stack([17.5 * np.sin(around), np.zeros(len(lip)), 17.5 * np.cos(around)])
    rings = [lip]
    for back, size, rise, round_ in (
        (-0.4, 0.95, 0, 0), (0.6, 0.88, 0, 0), (8, 0.86, 0, 0.05),
        (30, 0.84, 1, 0.3), (60, 0.80, 4, 0.75), (95, 0.80, 9, 1),
    ):  # fmt: skip
        ring = (lip - centre) * (size, 1.0 if back < 3 else 0.4, size)
        rings.append(centre + ring * (1 - round_) + circle * round_ + (0, back, rise))
    rings = np.stack(rings)
    ahead = rings.mean(axis=1)
    shades = np.array([0.42, 0.42, 0.40, 0.30, 0.16, 0.05, 0.02])
    # The lip is seen from the front; the rest of the duct from inside.
    lip_colour = (shades[0], shades[0], shades[0], 0.2)
    body.grid(rings[:2], (0, 400, 66), PLAIN, lip_colour)
    for i in range(1, len(rings) - 1):
        colour = np.empty((2, rings.shape[1], 4))
        colour[..., :3] = shades[i : i + 2, None, None]
        colour[..., 3] = 0.05
        body.grid(
            rings[i : i + 2],
            ahead[i : i + 2],
            PLAIN,
            colour.reshape(-1, 4),
            seen_from_inside=True,
        )
    last = rings[-1]
    body.grid(np.stack([last, np.broadcast_to(last.mean(axis=0), last.shape)]),
              last.mean(axis=0) + (0, 50, 0), PLAIN, _DARK)  # fmt: skip

    # The thin plate that keeps slow air from the body out of the intake.
    bl = np.linspace(-22, 22, 11)
    height = 75.3 + 1.9 * (bl / 22) ** 2
    front = 153.5 + 6.0 * (bl / 22) ** 2
    plate = [np.column_stack([bl, s_row, height]) for s_row in (front, np.full(11, 163.0))]
    body.slab(np.stack(plate) + (0, 0, 0.35), np.stack(plate) - (0, 0, 0.35), BODY)
    # The strut in the middle of the intake.
    _add_box(body, (-0.6, 176, 57), (0.6, 183, 77), _DUCT)


def _add_box(mesh: SkinBuilder, low, high, colour) -> None:
    (x1, s1, z1), (x2, s2, z2) = low, high
    top = np.array([[(x1, s1, z2), (x2, s1, z2)], [(x1, s2, z2), (x2, s2, z2)]], float)
    mesh.slab(top, top - (0, 0, z2 - z1), PLAIN, colour)


def _add_ball(
    mesh: SkinBuilder, centre, size, colour, kind=PLAIN, turns=12, arc=(0, 2 * pi)
) -> None:
    """`arc` limits it to a part of the way round: 0 is right, a quarter turn is up."""
    around = np.linspace(*arc, turns + 1)
    along = np.linspace(0, pi, turns // 2 + 2)
    shape = [
        [(sin(a) * cos(b), -cos(a), sin(a) * sin(b)) for b in around]  # nose to tail
        for a in along
    ]
    mesh.grid(np.array(shape) * size + centre, centre, kind, colour)


# --- wings, tails and fins ---

# Half the thickness of a wing section that is 1 thick, from its front (0) to its back (1).
# Close to the NACA 64-series shape used on the F-16; read from a graph, so estimated.
_FOIL_X = [0, 0.006, 0.0125, 0.025, 0.05, 0.1, 0.2, 0.3, 0.4, 0.5, 0.6, 0.7, 0.8, 0.9, 1]
_FOIL_Z = [0, 0.08, 0.11, 0.15, 0.205, 0.28, 0.38, 0.45, 0.49, 0.5, 0.45, 0.36, 0.25, 0.13, 0.015]


_STEPS = 0.5 - 0.5 * np.cos(np.linspace(0, pi, 11))  # closer together at the edges


class Foil:
    """A wing, tail or fin with straight edges, described by its four corners (inches)."""

    def __init__(self, root_front, root_back, tip_front, tip_back, root_thick, tip_thick) -> None:
        """Thickness is a fraction of the chord."""
        corners = [np.array(p, dtype=float) for p in (root_front, root_back, tip_front, tip_back)]
        self._corners = corners
        self._thick = (root_thick, tip_thick)
        normal = np.cross(corners[1] - corners[0], corners[2] - corners[0])
        self._normal = normal / np.linalg.norm(normal)

    def point(self, out: float, back: float, side: float = 0.0) -> np.ndarray:
        """`out` is 0 at the root and 1 at the tip; `back` is 0 at the front edge and 1 at
        the back edge. `side` is 1 for one skin, -1 for the other, 0 for the middle."""
        root_front, root_back, tip_front, tip_back = self._corners
        front = root_front + (tip_front - root_front) * out
        rear = root_back + (tip_back - root_back) * out
        chord = np.linalg.norm(rear - front)
        thick = (self._thick[0] + (self._thick[1] - self._thick[0]) * out) * chord
        depth = np.interp(back, _FOIL_X, _FOIL_Z)
        return front + (rear - front) * back + self._normal * side * depth * thick

    def chord(self, out: float) -> float:
        return float(np.linalg.norm(self.point(out, 1.0) - self.point(out, 0.0)))

    def add_hinge(self, mesh: SkinBuilder, kind: int, out, at_) -> None:
        """A round bar along a hinge, which hides the slit however far the part turns."""
        around = np.linspace(0, 2 * pi, 13)
        across = np.cross(self._normal, self.point(out[1], at_[1]) - self.point(out[0], at_[0]))
        across /= np.linalg.norm(across)
        middle = np.array([self.point(o, a) for o, a in zip(out, at_, strict=True)])
        rows = []
        for o, a, centre in zip(out, at_, middle, strict=True):
            radius = 0.96 * np.linalg.norm(self.point(o, a, 1.0) - centre)
            rows.append([centre + radius * (sin(t) * self._normal + cos(t) * across)
                         for t in around])  # fmt: skip
        mesh.grid(np.array(rows), middle, kind)

    def add_to(
        self, mesh: SkinBuilder, kind: int, out, front, back, thin=1.0, steps=_STEPS
    ) -> None:
        """Add the part between two lines along the span. `out` is (from, to); `front` and
        `back` give the start and end of the part as fractions of the chord, at both ends. `thin`
        below 1 makes a thinner part, to hide inside this one. `steps` is where the corners
        lie, from 0 at the front line to 1 at the back line."""
        chords = [self.chord(where) for where in out]
        skins = []
        for side in (1, -1):
            rows = []
            for part in np.linspace(0, 1, 6):
                where = out[0] + (out[1] - out[0]) * part
                # Lengths, unlike fractions of the chord, give a straight line between the ends.
                a, b = (
                    np.interp(part, (0, 1), np.multiply(ends, chords)) / self.chord(where)
                    for ends in (front, back)
                )
                rows.append([self.point(where, a + (b - a) * step, side * thin) for step in steps])
            skins.append(np.array(rows))
        mesh.slab(*skins, kind)


def _wing_front(bl: float) -> float:
    return _WING_FRONT + abs(bl) * _WING_SWEEP


_WING_ROOT_BL = 38.0  # where our panel starts, inside the body
_FLAP_FROM, _FLAP_TO = 54.0, 180.0  # leading-edge flap
_FLAPERON_FROM, _FLAPERON_TO = 41.5, 137.5


def _wing_out(bl: float) -> float:
    return (bl - _WING_ROOT_BL) / (_WING_HALF_SPAN - _WING_ROOT_BL)


def _wing_fraction(bl: float, s: float) -> float:
    return (s - _wing_front(bl)) / (_WING_BACK - _wing_front(bl))


def _flap_hinge(bl: float) -> float:
    return np.interp(bl, (54, 180), (_wing_front(54) + 27.0, _wing_front(180) + 12.0))


def _flaperon_hinge(bl: float) -> float:
    return _WING_BACK - (34.0 + (bl - 41.0) * (17.0 - 34.0) / 96.5)


def _wing(side: int) -> Foil:
    root, tip = side * _WING_ROOT_BL, side * _WING_HALF_SPAN
    return Foil(
        (root, _wing_front(root), CG_WL),
        (root, _WING_BACK, CG_WL),
        (tip, _wing_front(tip), CG_WL),
        (tip, _WING_BACK, CG_WL),
        0.04,  # NACA 64A204: 4% thick (widely published)
        0.04,
    )


def _tail(side: int) -> Foil:
    """The small tail of the F-16A before Block 15, scaled from NASA TP-1538, figure 2."""
    root, tip = 41.5, 107.0
    drop = (tip - root) * tan(radians(10.0))
    return Foil(
        (side * root, 466.5, 90.5),
        (side * root, 546.0, 90.5),
        (side * tip, 522.0, 90.5 - drop),
        (side * tip, 546.0, 90.5 - drop),
        0.055,
        0.035,
    )


_FIN = Foil((0, 443, 138.5), (0, 536, 138.5), (0, 532, 220), (0, 571.7, 220), 0.05, 0.035)
_FIN_TOP_OF_RUDDER = 0.915
_RUDDER_FRONT = ((508.0 - 443.0) / 93.0, (556.0 - 532.0) / 39.7)  # fraction of the chord


def _ventral(side: int) -> Foil:
    return Foil(
        (side * 20.5, 399, 66),
        (side * 20.5, 457, 68),
        (side * 26.0, 414, 40.5),
        (side * 26.0, 457, 49.5),
        0.035,
        0.03,
    )


def _add_fin(body: SkinBuilder) -> None:
    hinge = np.interp((0, _FIN_TOP_OF_RUDDER), (0, 1), _RUDDER_FRONT)
    _FIN.add_to(body, FIN, (0, _FIN_TOP_OF_RUDDER), (0, 0), hinge)
    _FIN.add_to(body, FIN, (_FIN_TOP_OF_RUDDER, 1), (0, 0), (1, 1))
    # The long ridge in front of the fin, and the housing below it.
    s = _stations((352, 443, 8), (443, 511, 6), (511, 537, 5))
    top = np.interp(s, (352, 443, 537), (119.0, 138.7, 138.7))
    half = np.interp(s, (352, 400, 443, 500, 537), (0.5, 3.4, 4.6, 4.4, 2.2))
    foot = np.interp(s, (352, 505, 537), (114.0, 113.0, 121.0))
    outlines = [
        np.array([(0, t), (h * 0.55, t - 0.5), (h * 0.85, t - 2.2), (h, (t + f) / 2),
                  (h * 1.25, f)])
        for t, h, f in zip(top, half, foot, strict=True)
    ]  # fmt: skip
    grid = _sections(s, outlines)
    grid = np.concatenate([_mirrored(grid)[:, ::-1], grid[:, 1:]], axis=1)
    centre = np.column_stack([np.zeros_like(s), s, foot])
    body.grid(grid, centre, FIN)
    half_end = grid[-1, 4:]
    body.grid(np.stack([half_end, _mirrored(half_end)]), (0, 500, 130), FIN)
    # Its underside, which sticks out over the nozzle.
    body.grid(grid[:, [0, -1]], centre + (0, 0, 20), FIN)
    # The rounded fairing on the back of the fin's tip.
    _add_ball(body, (0, 561, 216.5), (1.4, 10.6, 2.0), (1, 1, 1, 0.3), FIN)


def _add_rail(body: SkinBuilder, side: int) -> None:
    """The missile launcher on the wing tip. It carries nothing, like the physics."""
    outer = SPAN_M / INCH_M / 2
    s = np.array([322, 325, 332, 341, 346, 380, 420, 426.0])
    top = np.array([91.6, 92.5, 93.2, 93.6, 93.7, 93.7, 93.7, 93.7])
    low = np.array([90.6, 90.0, 89.6, 89.2, 87.6, 87.4, 87.4, 87.6])
    width = np.array([0.25, 0.6, 0.85, 1, 1, 1, 1, 1])
    middle, half = side * (outer + 179.8) / 2, (outer - 179.8) / 2
    across = np.array([-1, -0.8, 0.8, 1])
    skins = []
    for height, step in ((top, -0.7), (low, 0.7)):
        bl = middle + half * across * width[:, None]
        wl = height[:, None] + step * (abs(across) == 1)
        skins.append(np.stack([bl, np.broadcast_to(s[:, None], bl.shape), wl], axis=-1))
    body.slab(*skins, WING)


# --- canopy and pilot ---


def _canopy_grid(s: np.ndarray, grow: float = 1.0) -> np.ndarray:
    """The glass, standing on the canopy's lower edge."""
    top_s = (96, 101, 108, 116, 128, 142, 158, 172, 188, 205, 218, 228)
    top_wl = (113.2, 117.4, 122.4, 127.0, 132.4, 136.3, 138.0, 137.8, 136.0, 132.3, 129.0, 126.4)
    top = gentle_interpolation(s, top_s, top_wl)[:, 0]
    sills = _opening(s)
    angles = np.linspace(0, pi, 19)
    rows = []
    for station, height, (half, sill) in zip(s, top, sills, strict=True):
        bulge = 1 + 0.10 * np.sin(2 * np.minimum(angles, pi - angles))
        across = half * np.cos(angles) * bulge * grow
        up = sill + (height - sill) * np.sin(angles) ** 0.92 * grow
        rows.append(np.column_stack([across, np.full(19, station), up]))
    return np.array(rows)


def _bow_s(wl: np.ndarray) -> np.ndarray:
    """The frame behind the pilot leans back."""
    return 179.0 + (wl - 115.0) * 0.36


def _arch_edges() -> np.ndarray:
    """The front and back edge of the arch behind the pilot, from right to left."""
    edges = []
    for shift in (0.0, 4.2):
        points = _canopy_grid(np.array([183.0]), 1.012)[0]
        for _ in range(4):  # move each point to where the leaning arch meets the glass
            stations = _bow_s(points[:, 2]) + shift
            points = np.array(
                [_canopy_grid(np.array([v]), 1.012)[0, i] for i, v in enumerate(stations)]
            )
        edges.append(points)
    return np.stack(edges)


def canopy_arch() -> list[list[Point]]:
    """The arch's two edges in model axes, so a cockpit can show its inner side."""
    return [[at(*point) for point in edge] for edge in _arch_edges()]


def _add_canopy_frame(frame: SkinBuilder) -> None:
    # The arch: a strip lying on the glass.
    frame.grid(_arch_edges(), (0, 183, 118), PLAIN, _ARCH)
    # The rail along the bottom of the glass, on both sides.
    s = np.linspace(99, 228, 30)
    size = np.interp(s, (98, 110, 205, 228), (0, 1, 1, 0.1))[:, None]  # thin at both ends
    sills = _opening(s)
    for turn in 1, -1:
        foot = np.column_stack([sills[:, 0], s, sills[:, 1] - 0.1])
        steps = ((0, 0, 0), (0.55, 0, 0.2), (0.45, 0, 2.0), (-0.5, 0, 2.2))
        rows = np.stack([foot + size * step for step in steps], axis=1)
        rows = rows * (turn, 1, 1)
        frame.grid(rows, rows.mean(axis=1) - (3 * turn, 0, 1.0), BODY)


def _add_limb(mesh: SkinBuilder, points, radii, colour) -> None:
    """A round limb with rounded ends, through points (BL, s, WL)."""
    points, radii = np.array(points, float), np.array(radii, float)
    centres, sizes = [], []
    for i, (point, radius) in enumerate(zip(points, radii, strict=True)):
        ways = {0: (1, 1), len(points) - 1: (-1, -1)}
        if i in ways:  # a half ball
            toward = points[i + ways[i][0]] - point
            toward /= np.linalg.norm(toward)
            turn = np.linspace(0, pi / 2, 4)
            turn = turn if i == 0 else turn[::-1]
            centres += [point - toward * radius * cos(a) for a in turn]
            sizes += [max(radius * sin(a), 0.01) for a in turn]
        else:
            centres.append(point)
            sizes.append(radius)
    centres = np.array(centres)
    along = np.gradient(centres, axis=0)
    along /= np.linalg.norm(along, axis=1, keepdims=True)
    first = np.cross(along, (0.3, 0.1, 1.0))
    first /= np.linalg.norm(first, axis=1, keepdims=True)
    second = np.cross(along, first)
    around = np.linspace(0, 2 * pi, 11)[None, :, None]
    rings = first[:, None] * np.cos(around) + second[:, None] * np.sin(around)
    mesh.grid(centres[:, None] + rings * np.array(sizes)[:, None, None], centres, PLAIN, colour)


def _add_leaning_box(mesh: SkinBuilder, foot, half, height, thick, colour) -> None:
    """A box leaning back like the seat: 30 degrees (published)."""
    up = np.array([0, sin(radians(30)), cos(radians(30))]) * height
    back = np.array([0, cos(radians(30)), -sin(radians(30))]) * thick
    foot = np.array(foot, float)
    face = np.array([[foot + (x, 0, 0) + up * h for x in (-half, half)] for h in (0, 1)])
    mesh.slab(face, face + back, PLAIN, colour)


def _add_pilot(cockpit: SkinBuilder) -> None:
    """The seat, the pilot and the cover over the instruments. Estimated from photographs."""
    # The seat: back, cushion, the box with the parachute that holds the headrest, two rails.
    _add_leaning_box(cockpit, (0, 150.5, 98), 9.2, 27, 5, _SEAT)
    _add_leaning_box(cockpit, (0, 163.0, 121.5), 5.6, 11.5, 6, _SEAT)
    _add_leaning_box(cockpit, (0, 161.6, 122.3), 4.4, 8.5, 2.2, _CUSHION)
    for side in 1, -1:
        _add_leaning_box(cockpit, (side * 7.6, 161.5, 117.5), 1.3, 13.5, 6, _FRAME)
    # The pilot: body, neck, legs to the pedals, one hand on the stick, one on the throttle.
    _add_limb(cockpit, [(0, 146, 103), (0, 150, 109), (0, 153.8, 115.5)], (7.0, 7.4, 6.4), _SUIT)
    _add_limb(cockpit, [(-6.6, 155.2, 117.0), (6.6, 155.2, 117.0)], (3.6, 3.6), _SUIT)
    _add_limb(cockpit, [(0, 155, 117), (0, 156, 124)], (3.0, 2.7), _HARNESS)
    for side in 1, -1:
        shoulder, elbow = (side * 8.0, 155, 116.5), (side * 11.4, 148.5, 107.5)
        hand = (side * 11.6, 137, 108.0)
        _add_limb(cockpit, [shoulder, elbow, hand], (3.0, 2.4, 1.8), _SUIT)
        _add_ball(cockpit, (side * 11.6, 135.4, 108.4), (1.7, 2.4, 1.8), _HARNESS, turns=8)
        _add_limb(cockpit, [(side * 4.5, 144, 103), (side * 5.5, 125, 106.5)], (4.0, 3.0), _SUIT)
        # The straps over his chest.
        _add_limb(cockpit, [(side * 3.4, 154, 122.0), (side * 3.0, 147.3, 114.5)],
                  (0.9, 0.9), _HARNESS)  # fmt: skip
    _add_ball(cockpit, (0, 156.8, 127.6), (4.9, 5.7, 5.6), _HELMET, turns=16)
    _add_ball(cockpit, (0, 154.6, 127.6), (4.4, 4.3, 3.0), _VISOR, turns=16)
    # The oxygen mask and its hose.
    _add_ball(cockpit, (0, 151.6, 123.6), (2.0, 2.6, 2.2), _HARNESS, turns=8)
    _add_limb(cockpit, [(0, 150.4, 122.5), (1.5, 146.3, 116), (4, 146, 110)],
              (0.8, 0.8, 0.8), _HARNESS)  # fmt: skip
    # The cover over the instruments.
    bl = np.linspace(-1, 1, 9)
    rows = [
        np.column_stack([bl * w, np.full(9, s), z - 5.5 * abs(bl) ** 2.5])
        for s, w, z in ((108, 8, 111.5), (116, 11, 115.8), (128, 12, 117.6), (131, 12, 117.0))
    ]
    cockpit.slab(np.stack(rows), np.stack(rows) - (0, 0, 7), PLAIN, _INTERIOR)


# --- engine ---


def _tube(stations, wl: float = _ENGINE_WL, turns: int = 36) -> np.ndarray:
    """Circles around the engine's centre line, from (s, radius)."""
    around = np.linspace(0, 2 * pi, turns + 1)
    return np.array(
        [[(r * sin(a), s, wl + r * cos(a)) for a in around] for s, r in stations], float
    )


def _add_engine_ring(body: SkinBuilder) -> None:
    """The fixed metal ring between the body and the moving nozzle."""
    rings = _tube([(502, 24.6), (511, 24.9), (519, 23.9), (527, 22.4), (531, 21.5)])
    body.grid(rings, (0, 515, _ENGINE_WL), PLAIN, _STEEL)
    wall = _tube([(522.5, 0.0), (522.5, 21.0)])  # behind the hot plate
    body.grid(wall, (0, 500, _ENGINE_WL), PLAIN, _DARK)


def _nozzle_mesh(mesh: SkinBuilder) -> None:
    """Drawn fully closed. The shader widens it: `paint` holds how far around each point
    is, how much it moves (0 at the hinge, 1 at the end) and whether it is inside."""
    turns = 60
    length = _NOZZLE_END_S - _NOZZLE_HINGE_S
    part = np.array([0, 0.12, 0.3, 0.5, 0.75, 1.0])
    outer = _NOZZLE_HINGE_R + (NOZZLE_CLOSED_R - _NOZZLE_HINGE_R) * part**1.25

    def paint(moves, inside):
        moves = np.repeat(np.asarray(moves)[:, None], turns + 1, axis=1)
        turn = np.broadcast_to(np.linspace(0, 1, turns + 1), moves.shape)
        return np.stack([turn, moves, np.full(moves.shape, float(inside))], axis=-1)

    s = _NOZZLE_HINGE_S + length * part
    middle = np.column_stack([np.zeros_like(s), s, np.full_like(s, _ENGINE_WL)])
    rings = _tube(np.column_stack([s, outer]), turns=turns)
    mesh.grid(rings, middle, PETALS, (1, 1, 1, 0.45), paint(part, 0))
    # Inside: from the lip forwards to the hot plate.
    back = np.array([1.0, 0.985, 0.6, 0.2, -0.25])
    inner = np.array([1.0, 0.95, 0.96, 1.06, 1.18]) * NOZZLE_CLOSED_R
    moves = np.array([1.0, 1.0, 0.75, 0.3, 0.0])
    s = _NOZZLE_HINGE_S + length * back
    rings = _tube(np.column_stack([s, inner]), turns=turns)
    middle = np.column_stack([np.zeros_like(s), s, np.full_like(s, _ENGINE_WL)])
    mesh.grid(rings, middle, PETALS, (1, 1, 1, 0.1), paint(moves, 1), seen_from_inside=True)


def _glow_meshes(hinge: Point) -> tuple[SkinBuilder, SkinBuilder]:
    """The hot plate deep in the nozzle, and the afterburner flame behind it."""
    plate = SkinBuilder(_to_model, hinge)
    disc = _tube([(523, 0.01), (523, 9.0), (523, 15.2)])
    shades = np.repeat([[1, 1, 1, 1.0], [0.75, 0.75, 0.75, 1], [0.3, 0.3, 0.3, 1]], 37, axis=0)
    plate.grid(disc, (0, 500, _ENGINE_WL), PLAIN, shades)
    flame = SkinBuilder(_to_model, hinge)
    # An outer sheath, and a bright core with the pattern of shock waves.
    back = np.linspace(536, 766, 70)
    fade = (766 - back) / 230
    wide = 13.0 * np.minimum(1, 0.85 + (back - 536) / 200) * np.sin(fade * pi / 2) ** 0.6
    wave = 0.5 + 0.5 * np.cos((back - 562) / 27 * 2 * pi)  # 1 where the core is widest
    core = (3.5 + 5.5 * wave) * fade**0.5
    for radius, strength in ((wide, 0.35 * fade), (core, (1.1 - 0.75 * wave) * fade)):
        rings = _tube(np.column_stack([back, radius]), turns=20)
        shades = np.repeat(np.column_stack([strength] * 4), 21, axis=0)
        flame.grid(rings, (0, 600, _ENGINE_WL), PLAIN, shades)
    return plate, flame


def nozzle_opening(engine_power: float) -> float:
    """0 fully closed, 1 fully open. Estimated: like the real engine, the nozzle is half
    open at idle, closes towards full dry power, and opens wide with the afterburner."""
    dry = min(max(engine_power, 0.0), 1.0)
    afterburner = min(max(engine_power - 1.0, 0.0), 1.0)
    return max(0.5 * (1.0 - dry) ** 1.5, afterburner)


# --- the finished aircraft ---


def surface_angles(state: AircraftState) -> dict[str, float]:
    """How far each part turns about its hinge, in radians.

    Wing and tail hinges point right: a positive turn moves the back edge DOWN and the
    front edge UP. The rudder's hinge points up: a positive turn moves its back edge RIGHT.

    Which way must each part move?
    - Nose up:    push the tail down, so the tails' back edges go UP.
    - Roll right: lift the left side, so back edges go down on the left, up on the right.
    - Nose right: push the tail left, so the rudder's back edge goes RIGHT.
    - Leading-edge flaps go down, which for a front edge is a negative turn.
    - Speed brakes open like a mouth facing backwards: the upper plate's back edge goes
      up and the lower plate's goes down.
    """
    c = state.controls
    brake = max(c.speedbrake_rad, 0.0)
    return {
        "tail_left": -c.tail_symmetric_rad + c.tail_differential_rad,
        "tail_right": -c.tail_symmetric_rad - c.tail_differential_rad,
        "flaperon_left": c.flaperon_rad + c.aileron_rad,
        "flaperon_right": c.flaperon_rad - c.aileron_rad,
        "leading_edge_flap_left": -c.leading_edge_flap_rad,
        "leading_edge_flap_right": -c.leading_edge_flap_rad,
        "rudder": c.rudder_rad,
        "speedbrake_upper_left": -brake,
        "speedbrake_upper_right": -brake,
        "speedbrake_lower_left": brake,
        "speedbrake_lower_right": brake,
    }


# (s, half width) in inches, seen from above.
_SHADOW = [(0, 0), (20, 9.5), (50, 17), (100, 24), (150, 30), (200, 39.5), (247, 52), (264, 54)]
_SHADOW += [(369.4, 180), (369.5, 186), (414, 186), (414.1, 41), (466.5, 41), (522, 107)]
_SHADOW += [(546, 107), (546.1, 18), (559, 15), (571.7, 1)]


class F16Exterior(HingedModel):
    """The model, with its centre of gravity at the floating origin."""

    def __init__(self, parent: NodePath) -> None:
        super().__init__(parent, [((CG_S - s) * INCH_M, half * INCH_M) for s, half in _SHADOW])
        self._shape.setShader(make_shader(PAINT_VERTEX, PAINT_FRAGMENT))
        self._shape.setShaderInput("nozzle_scale", 1.0)
        self._power = 0.0

        body, cockpit, frame, glass = (SkinBuilder(_to_model) for _ in range(4))
        _add_body(body, cockpit)
        _add_tunnel(body)
        _add_fin(body)
        _add_engine_ring(body)
        self._add_small_parts(body)
        for side, name in ((-1, "left"), (1, "right")):
            self._add_wing(body, side, name)
            self._add_tail(side, name)
            self._add_speed_brakes(side, name)
            _add_rail(body, side)
            _ventral(side).add_to(body, BODY, (0, 1), (0, 0), (1, 1))
        self._add_rudder(body)
        self._add_nozzle()
        _add_pilot(cockpit)
        _add_canopy_frame(frame)
        glass.grid(_canopy_grid(np.linspace(96, 228, 34)), (0, 160, 100))

        self._shape.attachNewNode(body.node("body"))
        canopy = self._shape.attachNewNode(glass.node("canopy"))
        canopy.setShader(make_shader(PAINT_VERTEX, GLASS_FRAGMENT))
        canopy.setTransparency(TransparencyAttrib.M_alpha)
        canopy.setDepthWrite(False)
        self._around_pilot = [
            canopy,
            self._shape.attachNewNode(frame.node("canopy_frame")),
            self._shape.attachNewNode(cockpit.node("cockpit_section")),
        ]

    def _add_small_parts(self, body: SkinBuilder) -> None:
        # The probe on the nose. Its length makes up the published overall length.
        tip = (LENGTH_WITHOUT_PROBE_M - LENGTH_M) / INCH_M
        probe = [(tip, 0.02), (tip + 0.6, 0.3), (tip + 12, 0.35), (tip + 13, 0.75), (1.5, 1.0)]
        body.grid(_tube(probe, wl=83.25, turns=10), (0, -5, 83.25), PLAIN, _FRAME)
        # The gun's opening, on the left strake only.
        # Without its innermost part, which would show inside the cockpit.
        centre, size = np.array((-31.5, 200, 96.6)), np.array((4.0, 19, 4.6))
        _add_ball(body, centre, size, (1, 1, 1, 0.3), BODY, arc=(0.3 * pi, 1.5 * pi))
        # The opening is a dark patch lying on it, with its edge turned inwards.
        rows = []
        for part, height in (*((p, 1.012) for p in (0, 0.25, 0.5, 0.75, 1)), (1.04, 0.93)):
            row = []
            for turn in np.linspace(0, 2 * pi, 25):
                along = 0.315 * pi + part * 0.095 * pi * cos(turn)
                around = 0.93 * pi + part * 0.18 * pi * sin(turn)
                row.append((sin(along) * cos(around), -cos(along), sin(along) * sin(around)))
            rows.append(height * np.array(row) * size + centre)
        body.grid(np.array(rows), centre, PLAIN, _DARK)
        # The doors of the main landing gear bulge a little (estimated from photographs).
        for side in 1, -1:
            _add_ball(body, (side * 26.6, 318, 72.0), (5.2, 40, 8.5), (1, 1, 1, 0.3), BODY, 16)
        # Aerials: above the back, and under the intake.
        for front, foot, height in ((372, 119, 13), (196, 55.5, -7)):
            blade = Foil((0, front, foot), (0, front + 9, foot), (0, front + 5, foot + height),
                         (0, front + 10, foot + height), 0.08, 0.08)  # fmt: skip
            blade.add_to(body, FIN, (0, 1), (0, 0), (1, 1))

    def _hinged_foil(self, name, foil: Foil, kind: int, out, front, back, axis_at) -> None:
        """A moving part. Its hinge runs along the chord fractions `axis_at`."""
        ends = [foil.point(o, a) for o, a in zip(out, axis_at, strict=True)]
        if name != "rudder":  # the rudder's hinge points up, all others to the right
            ends.sort(key=lambda p: p[0])
        first, second = (at(*end) for end in ends)
        mesh = SkinBuilder(_to_model, first)
        foil.add_to(mesh, kind, out, front, back)
        if not name.startswith("tail"):
            foil.add_hinge(mesh, kind, out, axis_at)
        self._add_surface(name, first, LVector3f(*second) - LVector3f(*first), mesh.node(name))

    def _add_wing(self, body: SkinBuilder, side: int, name: str) -> None:
        wing = _wing(side)
        span = np.array([_FLAP_FROM, _FLAP_TO])
        out = [_wing_out(bl) for bl in span]
        hinge = [_wing_fraction(bl, _flap_hinge(bl)) for bl in span]
        self._hinged_foil(f"leading_edge_flap_{name}", wing, WING, out, (0, 0), hinge, hinge)

        span = np.array([_FLAPERON_FROM, _FLAPERON_TO])
        out = [_wing_out(bl) for bl in span]
        hinge = [_wing_fraction(bl, _flaperon_hinge(bl)) for bl in span]
        self._hinged_foil(f"flaperon_{name}", wing, WING, out, hinge, (1, 1), hinge)
        for bl in span:  # behind the slits at its two ends
            back = [_wing_fraction(b, _flaperon_hinge(bl)) for b in (bl - 0.4, bl + 0.4)]
            tab = [_wing_out(b) for b in (bl - 0.4, bl + 0.4)]
            wing.add_to(body, WING, tab, back, (0.995, 0.995), thin=0.9)

        # The fixed part between the flaps, in strips so that the hinges stay straight.
        edges = [_WING_ROOT_BL, _FLAPERON_FROM, _FLAP_FROM, 96.0, _FLAPERON_TO, 160.0, 180.0]
        for a, b in zip(edges, edges[1:], strict=False):
            inside = b <= _FLAP_FROM  # within the body there is no flap
            front = [0.0 if inside else _wing_fraction(bl, _flap_hinge(bl)) for bl in (a, b)]
            moving = a >= _FLAPERON_FROM and b <= _FLAPERON_TO
            back = [_wing_fraction(bl, _flaperon_hinge(bl)) if moving else 1.0 for bl in (a, b)]
            steps = _STEPS
            if b == _FLAP_FROM:
                # The next strip starts at the flap's hinge. Give this one the same corners
                # there, or the background shows through the join as faint dots.
                start = _wing_fraction(b, _flap_hinge(b)) / back[1]
                steps = np.append(start * _STEPS[:-1], start + (1 - start) * _STEPS)
            wing.add_to(body, WING, (_wing_out(a), _wing_out(b)), front, back, steps=steps)

    def _add_tail(self, side: int, name: str) -> None:
        """The whole tail turns, about a line along it."""
        # Straight out of the body at s = 513 (estimated). The tail is swept, so at the
        # tip the line passes in front of it: a negative fraction of the chord.
        pivot = ((513.0 - 466.5) / 79.5, (513.0 - 522.0) / 24.0)
        self._hinged_foil(f"tail_{name}", _tail(side), WING, (0, 1), (0, 0), (1, 1), pivot)

    def _add_rudder(self, body: SkinBuilder) -> None:
        out = np.array([0.0, _FIN_TOP_OF_RUDDER])
        hinge = np.interp(out, (0, 1), _RUDDER_FRONT)
        self._hinged_foil("rudder", _FIN, FIN, out, hinge, (1, 1), hinge)
        # Behind the slit above it.
        tab = _FIN_TOP_OF_RUDDER + np.array([-0.005, 0.005])
        _FIN.add_to(body, FIN, tab, (hinge[1], hinge[1]), (0.995, 0.995), thin=0.9)

    def _add_speed_brakes(self, side: int, name: str) -> None:
        bl = side * np.array([26.6, 31.0, 36.0, 40.6])
        for part, up in (("upper", 1), ("lower", -1)):
            hinge = at(side * 33.0, 511.0, 91.0 + up * 1.6)
            mesh = SkinBuilder(_to_model, hinge)
            rows = [(511.3, 2.05), (525, 1.75), (538, 1.1), (546, 0.45)]
            outside = np.array([[(x, s, 91.0 + up * z) for x in bl] for s, z in rows])
            inside = outside.copy()
            inside[..., 2] = 91.0 + up * 0.1
            mesh.slab(outside, inside, WING)
            label = f"speedbrake_{part}_{name}"
            self._add_surface(label, hinge, LVector3f(1, 0, 0), mesh.node(label))

    def _add_nozzle(self) -> None:
        hinge = at(0.0, _NOZZLE_HINGE_S, _ENGINE_WL)
        mesh = SkinBuilder(_to_model, hinge)
        _nozzle_mesh(mesh)
        self.nozzle = self._shape.attachNewNode(mesh.node("nozzle"))
        self.nozzle.setPos(*hinge)
        plate, flame = _glow_meshes(hinge)
        self._plate = add_glow(self.nozzle, plate.node("plate"), two_sided=False)
        self.flame = add_glow(self.nozzle, flame.node("flame"), two_sided=True)
        self.flame.setShader(make_shader(PAINT_VERTEX, FLAME_FRAGMENT))

    def update(self, state: AircraftState, altitude_m: float) -> None:
        self._move(state, surface_angles(state), altitude_m)
        if all(map(isfinite, state.engine_power)):  # else keep the last good value
            self._power = max(state.engine_power)  # one engine: both numbers are the same
        power = self._power
        opening = nozzle_opening(power)
        self.nozzle_radius_m = (
            NOZZLE_CLOSED_R + (NOZZLE_OPEN_R - NOZZLE_CLOSED_R) * opening
        ) * INCH_M
        scale = self.nozzle_radius_m / (NOZZLE_CLOSED_R * INCH_M)
        self.nozzle.setShaderInput("nozzle_scale", scale)

        dry = min(max(power, 0.0), 1.0)
        afterburner = min(max(power - 1.0, 0.0), 1.0)
        heat = 0.05 + 0.40 * dry**2 + 0.55 * afterburner
        self._plate.setShaderInput("glow", (1.0, 0.33 + 0.4 * afterburner, 0.10, heat))
        self.flame.setShaderInput("glow", (1.0, 0.60, 0.34, afterburner))
        if afterburner > 0.01:
            self.flame.show()
            self.flame.setScale(scale / 1.42, 0.5 + 0.5 * afterburner, scale / 1.42)
        else:
            self.flame.hide()
