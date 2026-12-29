"""The fixed 3D parts: walls, glareshield, seat, switches and HUD frame.

The outside model draws everything beyond the sill, and the deck behind the seat.
"""

from math import cos, pi, sin

import numpy as np

from f22sim.render.f16_cockpit import faces
from f22sim.render.f16_cockpit.layout import (
    _GLASS_BOTTOM,
    _GLASS_HALF_WIDTH,
    _GLASS_TOP,
    CANOPY_ARCH,
    CONSOLE_HEIGHT,
    HUD_FACE,
    LEFT_AUXILIARY,
    LEFT_CONSOLE,
    MAIN_PANEL,
    PEDESTAL,
    RIGHT_AUXILIARY,
    RIGHT_CONSOLE,
    SCOPE,
    SILL,
    STICK,
    sill_at,
)
from f22sim.render.f16_cockpit.solids import FLAT, Plane, Solid

_BLACK = (0.115, 0.116, 0.122)  # glareshield and walls
_DEEP = (0.060, 0.060, 0.064)
_WORN = (0.20, 0.185, 0.14)  # the scuffed edge of the glareshield
_GREY = faces.GREY
_LIGHT_GREY = (0.47, 0.50, 0.52)  # seat and floor
_KNOB = (0.40, 0.42, 0.43)
_METAL = (0.55, 0.54, 0.50)
_RAIL = (0.50, 0.51, 0.50)  # bare metal: edge of the sill, screws
_LATCH = (0.36, 0.37, 0.38)
_RIB = (0.165, 0.168, 0.175)
_PRESSED = (0.140, 0.142, 0.148)
_YELLOW = (0.78, 0.50, 0.06)
_OLIVE = (0.27, 0.27, 0.20)
_FLEECE = (0.060, 0.060, 0.063)


# --- switches ---


def toggle(s: Solid, plane: Plane, u, v, up=True) -> None:
    s.post(plane, u, v, [(0, 0.15), (0.10, 0.13)], (0.20, 0.20, 0.20), 8)
    s.post(plane, u, v, [(0.05, 0.05), (0.55, 0.075), (0.60, 0.04)], _METAL, 6, 0.5,
           lean=(0, 0.20 if up else -0.20))  # fmt: skip


def knob(s: Solid, plane: Plane, u, v, radius=0.30, height=0.45, turn=0.6) -> None:
    s.post(plane, u, v, [(0, radius * 1.12), (0.12, radius * 1.12), (0.14, radius),
                         (height, radius * 0.86)], _KNOB, 14, 0.2)  # fmt: skip
    # The white line that shows where it points.
    du, dv = sin(turn), cos(turn)
    wide = 0.022
    top = height + 0.006
    line = [(du * a + dv * b, dv * a - du * b) for a, b in (
        (0.05, -wide), (0.05, wide), (radius * 0.84, wide), (radius * 0.84, -wide))]  # fmt: skip
    s.face([plane.at(u + a, v + b, top) for a, b in line], (0.9, 0.9, 0.88), plane.at(u, v, -1))


def selector(s: Solid, plane: Plane, u, v) -> None:
    s.post(plane, u, v, [(0, 0.40), (0.15, 0.38)], _KNOB, 14, 0.2)
    s.box(plane, u, v, 0.20, 0.78, 0.15, 0.55, _KNOB, 0.2)
    s.box(plane, u, v + 0.18, 0.05, 0.40, 0.55, 0.56, (0.9, 0.9, 0.88))


def button(s: Solid, plane: Plane, u, v, radius=0.17, colour=(0.78, 0.79, 0.76)) -> None:
    s.post(plane, u, v, [(0, radius * 1.35), (0.10, radius * 1.3)], (0.03, 0.03, 0.03), 10)
    s.post(plane, u, v, [(0.10, radius), (0.24, radius * 0.95)], colour, 10, 0.3)


def _guard(s: Solid, plane: Plane, u, v) -> None:
    s.box(plane, u, v, 0.55, 0.75, 0, 0.35, (0.55, 0.05, 0.04), 0.3)
    toggle(s, plane, u, v)


def _console_controls(s: Solid, plane: Plane, panels) -> None:
    front = 0.0
    for _title, size, controls in panels:
        for i, (kind, x, along, *_words) in enumerate(controls):
            v = front - along
            if kind == "toggle":
                toggle(s, plane, x, v, up=i % 3 != 2)
            elif kind == "knob":
                knob(s, plane, x, v, turn=0.5 + i)
            elif kind == "bigknob":
                knob(s, plane, x, v, 0.46, 0.65, -0.7)
            elif kind == "selector":
                selector(s, plane, x, v)
            elif kind == "guard":
                _guard(s, plane, x, v)
            elif kind == "button":
                button(s, plane, x, v)
            elif kind == "lamp":
                button(s, plane, x, v, 0.16, (0.10, 0.10, 0.09))
        front -= size


def add_switches(s: Solid) -> None:
    face = HUD_FACE
    for x, turn in ((-1.65, 2.3), (0.05, 1.9), (1.75, -2.0)):
        knob(s, face, x, -1.28, 0.40, 0.60, turn)
    knob(s, face, -1.50, -4.28, 0.38, 0.55, 2.8)
    knob(s, face, 1.95, -4.28, 0.38, 0.55, 0.3)
    for x in (-1.90, -0.70, 0.50, 1.68):
        toggle(s, face, x, -2.58, up=x < 0)
    for x, y in ((-0.45, -3.62), (-0.45, -4.62), (0.62, -4.62)):
        toggle(s, face, x, y)

    main = MAIN_PANEL
    for x in (-1.3, -0.35, 0.6, 1.6):
        button(s, main, faces.STORES[0] + x, faces.STORES[1] + 2.12, 0.18)
    knob(s, main, faces.STORES[0] - 2.25, faces.STORES[1] + 2.12, 0.19, 0.30, 2.0)
    button(s, main, -12.2, -4.85, 0.18)
    button(s, main, -11.85, -7.45, 0.18)
    toggle(s, main, -12.5, -6.70, up=False)
    toggle(s, main, -12.3, -8.85)
    button(s, main, 6.98, -5.20, 0.17)
    knob(s, main, 6.55, -2.60, 0.20, 0.40)  # standby attitude: cage
    knob(s, main, 6.47, -8.50, 0.27, 0.45)
    selector(s, main, 6.47, -6.90)
    knob(s, main, 3.25, -10.15, 0.17, 0.30)  # attitude: pitch trim
    knob(s, main, -0.35, -10.30, 0.15, 0.25)  # airspeed index
    knob(s, PEDESTAL, -3.25, -3.35, 0.17, 0.30)  # pressure setting
    knob(s, PEDESTAL, 0.42, -3.35, 0.20, 0.30)  # heading set
    knob(s, PEDESTAL, 3.24, -3.35, 0.20, 0.30)  # course set
    for x in (-3.45, 3.45):
        s.post(SCOPE, x, -1.35, [(0, 0.17), (0.7, 0.13), (0.8, 0.15)], _METAL, 8, 0.4)

    left = LEFT_AUXILIARY
    toggle(s, left, 2.25, -1.45)
    for x in (-2.3, -0.8):
        toggle(s, left, x, -4.35, up=x > -1)
    button(s, left, 0.85, -4.85, 0.26, (0.85, 0.60, 0.06))
    button(s, left, -2.3, -6.75, 0.19)
    toggle(s, left, -0.6, -6.75, up=False)
    toggle(s, left, 0.0, -8.75)
    toggle(s, left, 1.9, -8.75, up=False)
    # Landing gear handle, up: the undercarriage is retracted. It ends in a small black wheel.
    s.box(left, 2.45, -3.15, 0.34, 0.8, 0.0, 1.5, _LIGHT_GREY)
    turns = [2 * pi * i / 14 for i in range(14)]
    rings = [
        [left.at(2.45 + side, -3.15 + 0.52 * cos(t), 1.9 + 0.52 * sin(t)) for t in turns]
        for side in (-0.30, 0.30)
    ]
    s.loft(rings, (0.03, 0.03, 0.03), 0.35)

    knob(s, RIGHT_AUXILIARY, faces.CLOCK[0] - 0.95, faces.CLOCK[1] - 0.95, 0.14, 0.25)
    button(s, RIGHT_AUXILIARY, 0.95, -8.0, 0.14)
    _console_controls(s, LEFT_CONSOLE, faces.LEFT_CONSOLE)
    _console_controls(s, RIGHT_CONSOLE, faces.RIGHT_CONSOLE)


# --- walls, glareshield, seat ---


_SILL_INNER = 0.93  # where the sill ends and the wall begins, as a part of its width


def _glareshield(s: Solid, side: int) -> None:
    rings = [
        [(3.05, 21.5, -7.5), (4.9, 21.3, -6.45), (8.7, 21.3, -6.55), (12.0, 21.3, -11.2),
         (12.5, 21.6, -14.9)],
        [(3.05, 30.0, -8.9), (4.8, 30.0, -8.3), (8.0, 30.0, -8.8), (10.9, 30.0, -13.2),
         (11.9, 30.0, -16.2)],
        [(3.05, 42.0, -13.3), (4.4, 42.0, -13.2), (6.2, 42.0, -13.8), (8.0, 42.0, -16.4),
         (9.2, 42.0, -17.5)],
        [(0.0, 50.6, -17.2), (1.5, 50.6, -17.2), (3.0, 50.6, -17.1), (4.2, 50.6, -17.0),
         (5.2, 50.6, -16.8)],
        [(0.0, 53.9, -14.9), (0.1, 53.9, -14.9), (0.2, 53.9, -14.9), (0.3, 53.9, -14.9),
         (0.5, 53.9, -14.9)],
    ]  # fmt: skip
    for ring in rings:  # the lower end meets the inner edge of the sill
        y = ring[-1][1] + (0.4 if ring is rings[0] else 0.0)
        x, z = sill_at(y)
        ring.append((x * _SILL_INNER, y, z - 0.1))
    rings = [[(side * x, y, z) for x, y, z in ring] for ring in rings]
    middle = (0.0, 34.0, -26.0)
    for a, b in zip(rings, rings[1:], strict=False):
        for i in range(5):
            s.face([a[i], a[i + 1], b[i + 1], b[i]], _BLACK, middle, 0.12)
    # The scuffed edge, and the dark underside that the pilot looks into.
    edge = rings[0]
    inner = [(x * 0.975, y + 0.05, z - 0.22) for x, y, z in edge]
    deep = [(x * 1.22, 27.5, z * 1.34) for x, _, z in edge]
    # Close the space above and beside the instrument panel.
    s.face([(0, 27.5, -20), (0, 27.5, deep[0][2]), *deep], _BLACK, (0, 60, -14), 0.0, light=0.45)
    for i in range(5):
        s.face([edge[i], edge[i + 1], inner[i + 1], inner[i]], _WORN, (0, 40, -10), 0.1)
        outside = (side * 40.0, 24.0, 25.0)
        dark = (0.7, 0.7, 0.25, 0.25)
        s.face([inner[i], inner[i + 1], deep[i + 1], deep[i]], _BLACK, outside, 0.05, light=dark)


def _hud_unit(s: Solid) -> None:
    face = HUD_FACE
    back = [(-3.12, 30, -14), (3.12, 30, -14), (3.12, 30, -9.9), (-3.12, 30, -9.9)]
    far = [(-3.0, 43, -17), (3.0, 43, -17), (3.0, 43, -14.6), (-3.0, 43, -14.6)]
    s.loft([[face.at(*p, -0.02) for p in ((-3.12, -5.95), (3.12, -5.95), (3.12, 0.12),
                                          (-3.12, 0.12))], back, far], _BLACK, 0.12)  # fmt: skip
    # The housing between the control panel and the glass, with its worn upper edge.
    front, top = 21.55, _GLASS_BOTTOM[1] + 0.05
    face_low, face_high = (front, -6.95), (front + 0.45, top)
    s.loft([[(x, *face_low), (x, *face_high), (x, 24.0, top), (x, 24.0, -6.95)]
            for x in (-_GLASS_HALF_WIDTH - 0.2, _GLASS_HALF_WIDTH + 0.2)], _DEEP, 0.2)  # fmt: skip
    s.tube([(-2.9, face_high[0], top), (2.9, face_high[0], top)], 0.06, (0.24, 0.225, 0.20), 6)
    # Cooling fins, and the handle under the panel.
    for i in range(10):
        s.box(face, -1.6 + i * 0.30, -6.25, 0.10, 0.5, -1.0, -0.1, (0.07, 0.07, 0.075))
    handle = [(-2.5, -5.9, 0.0), (-2.5, -6.7, 0.35), (-2.1, -7.0, 0.45), (2.1, -7.0, 0.45),
              (2.5, -6.7, 0.35), (2.5, -5.9, 0.0)]  # fmt: skip
    s.tube([face.at(*p) for p in handle], 0.16, (0.035, 0.035, 0.037), shine=0.35)

    # The side plates that hold the glass; they lean towards the pilot, like the glass.
    (by, bz), (ty, tz) = _GLASS_BOTTOM, _GLASS_TOP
    half = _GLASS_HALF_WIDTH
    for side in (-1, 1):
        outline = [(by - 0.45, bz - 1.4), (ty - 0.25, tz - 0.2), (ty + 0.35, tz),
                   (by + 0.9, bz + 2.2), (by + 3.6, bz - 1.5)]  # fmt: skip
        s.loft([[(side * x, y, z) for y, z in outline] for x in (half, half + 0.22)], _DEEP, 0.15)
        # The bright, worn front edge of each plate.
        s.tube([(side * (half + 0.11), by - 0.27, bz), (side * (half + 0.11), ty - 0.27, tz - 0.2)],
               0.05, (0.17, 0.16, 0.145), 5)  # fmt: skip
    # The thin, slightly curved upper edge of the glass.
    arch = []
    for i in range(11):
        part = i / 10 * 2 - 1
        arch.append((part * half, ty, tz + 0.35 * (1 - part * part)))
    s.tube(arch, 0.045, (0.20, 0.17, 0.12), 5)
    # The lens that throws the picture up at the glass.
    lens = Plane((0, 24.6, -7.75), (1, 0, 0), (0, 0.95, -0.30))
    s.post(lens, 0, 0, [(-0.4, 2.45), (0.02, 2.4)], _DEEP, 24)
    s.post(lens, 0, 0, [(0.0, 2.2), (0.10, 1.6), (0.14, 0.4)], (0.09, 0.15, 0.14), 24, 0.9)

    # Left: angle-of-attack lights. Right: refuelling and nose wheel lights (unlit).
    s.box(LAMPS_LEFT, 0, 0, 0.95, 1.95, -0.7, -0.01, _DEEP)
    s.box(LAMPS_RIGHT, 0, 0, 0.95, 1.95, -0.7, -0.01, _DEEP)
    s.box(LAMPS_LEFT, 0, -1.2, 0.5, 0.6, -0.6, -0.2, _DEEP)
    s.box(LAMPS_RIGHT, 0, -1.2, 0.5, 0.6, -0.6, -0.2, _DEEP)
    for i in range(3):
        s.box(LAMPS_RIGHT, 0, 0.58 - i * 0.58, 0.72, 0.46, 0, 0.02, (0.045, 0.06, 0.05), 0.4)


LAMPS_LEFT = Plane((-3.85, 21.2, -5.5), (1, 0, 0), (0, 0.18, 1))
LAMPS_RIGHT = Plane((3.85, 21.2, -5.5), (1, 0, 0), (0, 0.18, 1))
# The warning lights on the slanting sides of the glareshield, turned towards the pilot.
EYEBROW_LEFT = Plane((-9.55, 22.4, -10.0), (0.62, 0.12, 0.78), (-0.72, 0.35, 0.60))
EYEBROW_RIGHT = Plane((9.55, 22.4, -10.0), (0.62, -0.12, -0.78), (0.72, 0.35, 0.60))


def _walls(s: Solid) -> None:
    for side in (-1, 1):
        sill = [(side * x, y, z) for x, y, z in SILL]
        for a, b in zip(sill, sill[1:], strict=False):
            inward = _SILL_INNER
            low_a, low_b = ((p[0] * 0.97, p[1], -35.0) for p in (a, b))
            top_a, top_b = ((p[0] * inward, p[1], p[2] - 0.1) for p in (a, b))
            under_a, under_b = ((p[0] * inward, p[1], p[2] - 1.1) for p in (a, b))
            outside = (side * 60.0, (a[1] + b[1]) / 2, -24.0)
            below = (side * 14.0, (a[1] + b[1]) / 2, -40.0)
            s.face([a, b, top_b, top_a], (0.11, 0.11, 0.115), below, 0.25)
            s.face([top_a, top_b, under_b, under_a], _BLACK, outside, 0.15)
            shade = (0.85, 0.85, 0.35, 0.35)
            s.face([under_a, under_b, low_b, low_a], _BLACK, outside, 0.05, light=shade)
        # The ledge between each console and the wall.
        plane = Plane((side * 14.9, 0, CONSOLE_HEIGHT), (1, 0, 0), (0, 1, 0))
        s.box(plane, 0, -4.0, 1.7, 37.0, -5.0, 0.6, _BLACK, 0.05, 0.8)
        # Below the consoles, beside the seat.
        s.box(plane, side * -5.0, -4.0, 9.0, 37.0, -7.0, -0.3, _DEEP, 0.0, 0.5)
        # Under the auxiliary panels.
        aux = LEFT_AUXILIARY if side < 0 else RIGHT_AUXILIARY
        size = 10.5 if side < 0 else 13.6
        s.box(aux, 0, -size / 2, 7.3, size, -2.5, -0.02, _DEEP, 0.05, 0.7)
        s.box(aux, side * 3.9, -size / 2 + 0.5, 1.3, size + 1, -2.5, 0.4, _BLACK, 0.05, 0.7)
        _wall_details(s, side)
    floor = [(-15.5, 53, -35), (15.5, 53, -35), (15.5, -35.9, -35), (-15.5, -35.9, -35)]
    s.face(floor, _LIGHT_GREY, (0, 0, -60), 0.0, light=0.13)
    wall = [(-10.5, 41, -35), (10.5, 41, -35), (10.5, 41, -18), (-10.5, 41, -18)]
    s.face(wall, _DEEP, (0, 60, -20), 0.0, light=0.4)
    # The dark plate that the instruments are mounted on.
    plate = [(-13.6, -10.7), (12.6, -10.7), (12.6, -5.5), (9.4, 0.3), (-9.4, 0.3), (-13.6, -5.5)]
    s.face([MAIN_PANEL.at(*p, -0.12) for p in plate], _BLACK, MAIN_PANEL.at(0, -5, -5), 0.0,
           light=0.7)  # fmt: skip
    s.box(MAIN_PANEL, -10.85, -7.0, 0.85, 7.0, -0.1, 0.25, (0.10, 0.105, 0.11))
    # The canopy's frame behind the pilot: the inner side of the outside model's arch.
    centre = np.array((0.0, -30.0, -15.0))
    rings = []
    for front, back in zip(*CANOPY_ARCH, strict=True):
        inner = [centre + (np.array(p) - centre) * (0.94, 1.0, 0.94) for p in (back, front)]
        rings.append([front, back, *inner])
    s.loft(rings, (0.13, 0.135, 0.14), 0.2)


def _wall_details(s: Solid, side: int) -> None:
    """The metal edge, screws, ribs and pressed panels of the side walls, as on photographs of
    the right wall. The left wall is assumed to be its mirror image, without the handles."""
    edge = [np.array((side * x, y, z)) for x, y, z in SILL]
    s.tube([p + (0, 0, 0.03) for p in edge], 0.10, _RAIL, 5, 0.6)
    sill = [np.array((side * sill_at(y)[0], y, sill_at(y)[1])) for y in (-34, -18, -2, 14, 28)]
    for a, b in zip(sill, sill[1:], strict=False):  # beside and behind the pilot
        length = float(np.linalg.norm(b - a))
        # A plane on the wall under this piece of sill: u is backwards on the right side and
        # forwards on the left, v is down from the sill's inner edge when negative.
        inner_a, inner_b = (p * (_SILL_INNER, 1, 1) - (0, 0, 1.1) for p in (a, b))
        low = b * (0.97, 1, 0) - (0, 0, 35.0)
        start, along = (inner_b, inner_a - inner_b) if side > 0 else (inner_a, inner_b - inner_a)
        wall = Plane(start, along, inner_b - low)
        # The sill's upper side, seen from above, and its screws.
        top = Plane((a + b) / 2 * (0.965, 1, 1) - (0, 0, 0.04), (1, 0, 0), (0, *(b - a)[1:]))
        count = max(int(length / 4.0), 2)
        for i in range(count):
            s.post(top, 0, (i + 0.5) / count * length - length / 2, [(0, 0.15), (0.05, 0.13)],
                   _RAIL, 8, 0.6)  # fmt: skip
        s.box(wall, length / 2, -0.35, length, 0.30, -0.4, 0.14, _RIB, 0.3)
        s.box(wall, length / 2, -6.6, length, 0.55, -0.4, 0.45, _RIB, 0.25, 0.85)
        bays = max(round(length / 6.0), 1)
        bay = length / bays
        for i in range(bays):
            s.box(wall, i * bay + 0.25, -3.4, 0.45, 5.8, -0.4, 0.28, _RIB, 0.25, 0.9)
            s.box(wall, i * bay + 0.25, -8.6, 0.45, 3.6, -0.4, 0.28, _RIB, 0.2, 0.6)
            for v, height, light in ((-3.4, 4.6, 0.95), (-8.6, 2.6, 0.7)):
                s.box(wall, (i + 0.5) * bay + 0.25, v, bay - 1.5, height, -0.4, 0.08, _PRESSED,
                      0.2, light)  # fmt: skip
            for v in (-1.0, -5.8):
                s.post(wall, i * bay + 0.25, v, [(0.28, 0.11), (0.32, 0.09)], _RAIL, 6, 0.5)
    # Latches on the canopy sill.
    for y in (-9.0, 15.0):
        x, z = sill_at(y)
        latch = Plane((side * x * 0.94, y, z - 0.6), (0, -side, 0), (0, 0, 1))
        s.box(latch, 0, 0, 2.6, 0.7, -0.4, 0.30, _LATCH, 0.45)
        for u in (-0.85, 0.85):
            s.post(latch, u, 0, [(0.3, 0.26), (0.55, 0.24)], _RAIL, 10, 0.6)
    if side > 0:
        # Grey lever with a black grip, and behind it a hooked handle on a bracket.
        lever = Plane((sill_at(5.5)[0] * 0.935, 5.5, -19.5), (0, -1, 0), (0, 0, 1))
        s.box(lever, -1.9, 0.6, 1.5, 1.7, -0.2, 0.45, _LATCH, 0.4)
        s.box(lever, 0.1, -0.5, 1.6, 2.6, 0.1, 0.65, _LATCH, 0.4)
        s.box(lever, 0.3, 0.55, 4.0, 0.45, 0.45, 0.80, _LATCH, 0.4)
        s.tube(
            [lever.at(2.31, 0.52, 0.62), lever.at(4.6, 0.35, 0.62)], 0.27, (0.03, 0.03, 0.032), 8
        )
        for u, v in ((-2.3, 1.1), (-1.5, 1.1), (-0.3, 0.1), (0.5, -1.3)):
            s.post(lever, u, v, [(0.4, 0.15), (0.75, 0.13)], _RAIL, 8, 0.6)
        hook = Plane((sill_at(-3.0)[0] * 0.935, -3.0, -18.5), (0, -1, 0), (0, 0, 1))
        s.box(hook, 0, 0, 2.0, 0.8, -0.2, 0.4, _LATCH, 0.4)
        s.box(hook, 0, -1.6, 0.8, 3.0, 0.1, 0.8, _LATCH, 0.4)
        s.tube([hook.at(0, -2.6, 0.8), hook.at(-1.0, -2.7, 1.6), hook.at(-1.3, -4.6, 1.8)], 0.35,
               _LATCH, 8, 0.5)  # fmt: skip


def _pedestal_body(s: Solid) -> None:
    s.box(PEDESTAL, 0, -2.0, 7.46, 4.1, -6.0, -0.02, _GREY, 0.1, 0.7)
    outline = [(-3.72, -7.0), (3.72, -7.0), (3.72, 0), (-3.72, 0)]
    s.loft(
        [[SCOPE.at(*p, h) for p in outline] for h in (-9.0, 0.38)], (0.10, 0.10, 0.105), 0.1, 0.7
    )
    # Rudder pedals, far down in the tunnels, are separate moving parts.


def _seat(s: Solid) -> None:
    # The pan rises towards the knees.
    pan = [(-7.2, -1, -31.0), (7.2, -1, -31.0), (7.0, 15.0, -29.6), (-7.0, 15.0, -29.6)]
    low = [(x, y, z - 3.5) for x, y, z in pan]
    s.loft([low, pan], _FLEECE, 0.0, 0.85)
    for side in (-1, 1):  # thigh cushions
        rings = []
        for y, z, wide in (
            (0.5, -30.9, 3.0),
            (7.0, -30.3, 3.0),
            (11.0, -29.4, 3.1),
            (14.8, -29.0, 2.9),
        ):
            turns = [pi * i / 8 for i in range(9)]
            rings.append([(side * 3.6 + wide * cos(t), y, z + 1.1 * sin(t)) for t in turns])
        s.loft(rings, _FLEECE, 0.0, 0.9)
        guard = [(side * 7.3, 10, -31), (side * 7.3, 17.5, -31), (side * 7.3, 18.6, -25.0),
                 (side * 7.3, 16.5, -24.2), (side * 7.3, 12.5, -28.0)]  # fmt: skip
        s.loft([guard, [(x + side * 0.25, y, z) for x, y, z in guard]], _LIGHT_GREY, 0.2)

    # The back is reclined 30 degrees (published). Sizes and places as in the outside model.
    def leaning(y, z):  # u is to the left here, so that "out" is towards the pilot
        return Plane((0, y, z), (-1, 0, 0), (0, -sin(pi / 6), cos(pi / 6)))

    back = leaning(-0.5, -29.8)
    s.box(back, 0, 13.5, 14.0, 27.0, -5.0, -0.5, (0.20, 0.21, 0.21), 0.1, 0.8)
    for i in range(7):
        s.box(back, -4.8 + i * 1.6, 13.0, 1.5, 25.0, -0.5, 0.0, _OLIVE, 0.0, 0.8)
    s.box(leaning(-13.0, -6.3), 0, 5.75, 11.2, 11.5, -6.0, 0.0, (0.13, 0.13, 0.135))
    s.box(leaning(-11.6, -5.5), 0, 4.25, 8.8, 8.5, -2.2, 0.0, _OLIVE, 0.0, 0.9)
    for side in (-1, 1):
        s.box(leaning(-11.5, -10.3), side * 7.6, 6.75, 2.6, 13.5, -6.0, 0.0, (0.21, 0.22, 0.235))
    # The yellow ejection handle between the legs.
    loop = [
        (-0.5, 14.6, -29.0),
        (-1.75, 15.6, -26.9),
        (-1.6, 16.0, -25.6),
        (-0.8, 16.2, -25.0),
        (0.8, 16.2, -25.0),
        (1.6, 16.0, -25.6),
        (1.75, 15.6, -26.9),
        (0.5, 14.6, -29.0),
    ]
    s.tube(loop, 0.25, _YELLOW, 8, 0.25)
    s.tube([(0, 14.6, -29.0), (0, 16.2, -25.0)], 0.2, _YELLOW, 6)


def _stick_base(s: Solid) -> None:
    s.box(STICK, 0.0, 0.2, 7.2, 5.2, -2.0, -0.02, _BLACK, 0.1)
    s.box(STICK, 0.2, 0.0, 2.6, 3.4, 0, 0.9, (0.33, 0.34, 0.35), 0.15)


def fixed_parts() -> Solid:
    s = Solid()
    for side in (-1, 1):
        _glareshield(s, side)
    _hud_unit(s)
    _walls(s)
    _pedestal_body(s)
    _seat(s)
    _stick_base(s)
    add_switches(s)
    for plane in (EYEBROW_LEFT, EYEBROW_RIGHT):
        s.box(plane, 0, 0, 2.75, 0.95, -0.5, -0.02, _DEEP)
    return s


# --- moving parts, drawn around their own turning point ---


def side_stick() -> Solid:
    """The black grip, with its trim hat, buttons and red trigger."""
    s = Solid()
    s.post(_UPRIGHT, 0, 0, [(0.7, 1.15), (1.0, 1.2), (1.25, 1.0), (1.5, 1.15), (1.75, 0.95),
                            (2.0, 1.05), (2.3, 0.8)], (0.40, 0.41, 0.42), 14)  # fmt: skip
    s.post(_UPRIGHT, 0, 0, [(2.3, 1.45), (2.5, 1.5), (2.65, 1.2)], (0.03, 0.03, 0.032), 14, 0.35)
    black = (0.032, 0.032, 0.035)
    rings = []
    for z, y, wide, deep in ((2.5, 0.0, 0.62, 0.72), (3.6, -0.15, 0.60, 0.74), (5.0, -0.1, 0.62,
                             0.80),
                             (6.0, 0.25, 0.66, 0.95), (6.9, 0.70, 0.78, 1.10), (7.6, 0.95, 0.74,
1.0),
                             (7.9, 1.0, 0.5, 0.7)):  # fmt: skip
        turns = [2 * pi * i / 14 for i in range(14)]
        rings.append([(wide * cos(t), y + deep * sin(t), z) for t in turns])
    s.loft(rings, black, 0.35)
    top = Plane((0, 0.9, 7.85), (1, 0, 0), (0, 1, 0.1))
    s.post(top, 0.05, -0.35, [(0, 0.26), (0.18, 0.24), (0.3, 0.12)], (0.5, 0.5, 0.5), 12, 0.3)
    s.post(top, -0.45, 0.1, [(-0.1, 0.15), (0.16, 0.14)], (0.75, 0.04, 0.03), 10, 0.4)
    s.post(top, 0.40, 0.35, [(-0.1, 0.17), (0.2, 0.14)], (0.10, 0.10, 0.105), 10)
    s.tube([(0, 1.75, 6.6), (0, 1.95, 6.1), (0, 1.75, 5.6)], 0.14, (0.75, 0.04, 0.03), 6)
    s.tube([(-0.6, -0.1, 4.6), (-0.85, -0.15, 4.6)], 0.24, (0.55, 0.56, 0.56), 10)
    return s


def throttle_grip() -> Solid:
    s = Solid()
    s.box(_UPRIGHT, -0.4, 0, 0.35, 1.1, -0.5, 3.0, (0.33, 0.34, 0.35), 0.3)
    rings = []
    for x, wide, tall in ((-0.7, 0.55, 0.7), (-0.4, 0.85, 1.05), (1.2, 0.95, 1.15), (2.4, 0.85,
                          1.05),
                          (2.7, 0.55, 0.7)):  # fmt: skip
        turns = [2 * pi * i / 14 for i in range(14)]
        rings.append([(x, wide * cos(t) - 0.2, 3.4 + tall * sin(t)) for t in turns])
    s.loft(rings, (0.032, 0.032, 0.035), 0.35)
    for x, z, colour in ((0.3, 4.0, (0.45, 0.45, 0.45)), (1.3, 4.1, (0.10, 0.10, 0.11)),
                         (2.0, 3.6, (0.45, 0.45, 0.45))):  # fmt: skip
        s.tube([(x, -0.8, z), (x, -1.45, z + 0.1)], 0.17, colour, 8)
    return s


_UPRIGHT = Plane((0, 0, 0), (1, 0, 0), (0, 1, 0))


def rudder_pedal() -> Solid:
    s = Solid()
    s.box(FLAT, 0, 0, 3.4, 4.6, -0.3, 0.3, (0.16, 0.16, 0.17))
    for i in range(4):
        s.box(FLAT, 0, -1.5 + i, 3.0, 0.35, 0.3, 0.45, (0.09, 0.09, 0.095))
    s.box(FLAT, 0, -4.0, 0.8, 4.0, -0.4, 0.0, (0.3, 0.3, 0.3))
    return s


def pointer(length: float, width: float, colour=faces.WHITE, hub: float = 0.0,
            tail: float = 0.05) -> Solid:  # fmt: skip
    """A dial pointer that points up until it is turned.

    On the photographs nearly all of them are plain white bars that start at the middle.
    """
    s = Solid()
    w = width / 2
    behind = (0, 1, 0)
    tip = [(-w, -tail), (w, -tail), (w, length - width), (0, length), (-w, length - width)]
    s.face([FLAT.at(u, v) for u, v in tip], colour, behind)
    if hub:
        s.post(FLAT, 0, 0, [(0.0, hub), (0.05, hub * 0.9)], (0.06, 0.06, 0.065), 12)
    return s
