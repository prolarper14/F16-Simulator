"""The shapes and numbers of the HUD, as lines. Plain maths, without graphics.

Flat symbols are in degrees right of and above the nose axis. F16_HUD.md gives the sources.
"photo" means: measured in the photographs listed there, good to about a tenth.
"""

from dataclasses import dataclass
from math import ceil, cos, floor, hypot, pi, radians, sin, tan

import numpy as np

from f22sim.ui.strokes import CHAR_HEIGHT_DEG, lines_through, text_lines, text_width

# --- scales ---
SCALE_X = 3.3  # from the middle to the speed and height scales; photo 6.2, moved in to fit
SCALE_Y = -6.2  # photo
SCALE_HALF_HEIGHT = 2.4  # photo
SPEED_DEG_PER_KNOT = 1.45 / 50  # photo
HEIGHT_DEG_PER_FOOT = 1.45 / 500  # photo
HEADING_Y = -8.95  # photo 9.2, moved up to clear a marker held at the lower edge
HEADING_HALF_WIDTH = 2.3  # photo 3.7, made narrower to fit
HEADING_DEG_PER_DEG = 0.23  # photo
STATUS_Y = -9.3  # the first of the three lines at the lower left; photo, moved in
_BOX_HALF_HEIGHT = 0.5  # tuned, to fit our larger digits
_LABEL_CLEAR_OF_BOX = 0.85  # tuned: hide the scale numbers that would touch the box

# --- pitch ladder and markers ---
BAR_STEP_DEG = 5  # photo
BAR_INNER_DEG, BAR_OUTER_DEG = 0.93, 1.62  # photo 0.93 and 2.4, shorter to clear the scales
_TAB_DEG = 0.35  # photo
_HORIZON_GAP_DEG = 1.0  # photo
_HORIZON_REACH_DEG = 20.0  # past the edge of the glass, which cuts it off
_NUMBER_MARGIN_DEG = 0.1  # tuned: free space round a ladder number
FAR_M = 100.0  # metres; far away, so that the eye's place hardly matters


@dataclass(frozen=True, slots=True)
class Readings:
    """The numbers on the glass, in the pilot's units."""

    knots: float
    feet: float
    heading_deg: float
    g: float
    most_g: float
    mach: float


def _limit(value: float, low: float, high: float) -> float:
    return max(low, min(high, value))


def speed_text(knots: float) -> str:
    return f"{_limit(knots, 0, 9999):.0f}"


def height_text(feet: float) -> str:
    """To the nearest 10 feet, because the last digit would only flicker."""
    return f"{round(_limit(feet, -9990, 99990) / 10) * 10:,}"


def heading_text(heading_deg: float) -> str:
    """Three digits. North is 360 in speech, but a HUD shows 000."""
    return f"{round(heading_deg) % 360:03d}"


def g_text(g: float) -> str:
    return f"{round(_limit(g, -99, 99), 1) + 0.0:.1f}"  # + 0.0 turns -0.0 into 0.0


def mach_text(mach: float) -> str:
    return f"{_limit(mach, 0, 9.99):.2f}"


def _marks(value: float, per_unit: float, reach: float, step: int):
    """(number, distance from the middle) for each mark of a moving scale that is in sight."""
    first, last = ceil((value - reach / per_unit) / step), floor((value + reach / per_unit) / step)
    return [(i * step, (i * step - value) * per_unit) for i in range(first, last + 1)]


# Where the numbers stand: left, bottom, right, top. The pitch ladder leaves these places free
# for easy reading. In the photographs it runs straight through them.
KEPT_FREE = (
    (-SCALE_X - 2.55, SCALE_Y - 0.55, -SCALE_X - 0.15, SCALE_Y + 0.55),  # speed box
    (-SCALE_X + 0.15, SCALE_Y - 0.1, -SCALE_X + 0.75, SCALE_Y + 0.85),  # its letter C
    (SCALE_X + 0.15, SCALE_Y - 0.55, SCALE_X + 3.1, SCALE_Y + 0.55),  # height box
    (-2.8, HEADING_Y - 1.3, 2.8, HEADING_Y - 0.2),  # heading numbers
    (-SCALE_X - 2.1, SCALE_Y + 2.75, -SCALE_X - 0.05, SCALE_Y + 3.55),  # g
    (-5.1, STATUS_Y - 2.1, -3.4, STATUS_Y + 0.4),  # Mach, highest g, NAV
)
# The ladder's lines may cross these places, but its numbers may not: two numbers on top of
# each other, or side by side, can read as a third.
NO_LADDER_NUMBERS = (
    *KEPT_FREE,
    (-SCALE_X - 1.3, SCALE_Y - 2.75, -SCALE_X + 0.1, SCALE_Y + 2.75),  # speed scale
    (SCALE_X - 0.1, SCALE_Y - 2.75, SCALE_X + 2.4, SCALE_Y + 2.75),  # height scale
    (SCALE_X - 0.5, SCALE_Y - 0.05, SCALE_X, SCALE_Y + 0.05),  # the line at the height box
    (-2.4, HEADING_Y - 0.2, 2.4, HEADING_Y + 0.15),  # heading marks
    (-0.05, HEADING_Y, 0.05, HEADING_Y + 0.7),  # the heading's upright line, which looks like a 1
    (-0.4, -0.4, 0.4, 0.4),  # gun cross
)


def _line(x1, y1, x2, y2) -> np.ndarray:
    return np.array([[[x1, y1], [x2, y2]]], dtype=float)


def _box_with_point(side: int, widest: str) -> np.ndarray:
    """The frame around a number, with a point towards the scale. side: -1 left, 1 right."""
    tip, near = SCALE_X + 0.2, SCALE_X + 0.42
    far = near + text_width(widest) + 0.16
    h = _BOX_HALF_HEIGHT
    shape = [(tip, 0), (near, h), (far, h), (far, -h), (near, -h), (tip, 0)]
    return lines_through((side * x, SCALE_Y + y) for x, y in shape)


def speed_scale(knots: float) -> list[np.ndarray]:
    knots = _limit(knots, 0.0, 9999.0)
    parts = [
        _box_with_point(-1, "8888"),
        text_lines(speed_text(knots), -SCALE_X - 0.45, SCALE_Y, align=1),
        # C for calibrated airspeed, above the line that marks the reading.
        text_lines("C", -SCALE_X + 0.25, SCALE_Y + 0.42),
        _line(-SCALE_X + 0.15, SCALE_Y, -SCALE_X + 0.7, SCALE_Y),
    ]
    for number, y in _marks(knots, SPEED_DEG_PER_KNOT, SCALE_HALF_HEIGHT, 10):
        if number < 0:
            continue
        major = number % 50 == 0
        parts.append(_line(-SCALE_X - (0.25 if major else 0.1), SCALE_Y + y,
                           -SCALE_X + 0.1, SCALE_Y + y))  # fmt: skip
        if major and abs(y) > _LABEL_CLEAR_OF_BOX:
            label = f"{number // 10:02d}"
            parts.append(text_lines(label, -SCALE_X - 0.4, SCALE_Y + y, align=1))
    return parts


def height_scale(feet: float) -> list[np.ndarray]:
    feet = _limit(feet, -9990.0, 99990.0)
    parts = [
        _box_with_point(1, "88,888"),
        text_lines(height_text(feet), SCALE_X + 0.45, SCALE_Y),
        _line(SCALE_X - 0.5, SCALE_Y, SCALE_X - 0.15, SCALE_Y),
    ]
    for number, y in _marks(feet, HEIGHT_DEG_PER_FOOT, SCALE_HALF_HEIGHT, 100):
        major = number % 500 == 0
        parts.append(_line(SCALE_X - 0.1, SCALE_Y + y,
                           SCALE_X + (0.25 if major else 0.1), SCALE_Y + y))  # fmt: skip
        if major and abs(y) > _LABEL_CLEAR_OF_BOX:
            sign, size = "-" if number < 0 else "", abs(number)
            label = f"{sign}{size // 1000},{size % 1000 // 100}"  # 26,5 is 26 500 feet
            parts.append(text_lines(label, SCALE_X + 0.4, SCALE_Y + y))
    return parts


def heading_scale(heading_deg: float) -> list[np.ndarray]:
    y, w, h = HEADING_Y - 0.75, 0.76, _BOX_HALF_HEIGHT
    corners = [(-w, y - h), (w, y - h), (w, y + h), (-w, y + h), (-w, y - h)]
    parts = [
        lines_through(corners),
        text_lines(heading_text(heading_deg), 0.0, y, align=0.5),
        _line(0, HEADING_Y + 0.15, 0, HEADING_Y + 0.65),
    ]
    for number, x in _marks(heading_deg, HEADING_DEG_PER_DEG, HEADING_HALF_WIDTH, 5):
        major = number % 10 == 0
        parts.append(_line(x, HEADING_Y - 0.15, x, HEADING_Y + (0.1 if major else -0.02)))
        if major and abs(x) > 1.3:
            parts.append(text_lines(f"{number % 360 // 10:02d}", x, y, align=0.5))
    return parts


def panel(readings: Readings) -> np.ndarray:
    """Everything that stays in place on the glass, shape (n, 2, 2), in degrees."""
    arm, gap = 0.37, 0.10  # the gun cross; photo
    left = -5.0
    return np.concatenate([
        *(_line(gap * x, gap * y, arm * x, arm * y) for x, y in ((1, 0), (-1, 0), (0, 1), (0, -1))),
        *speed_scale(readings.knots),
        *height_scale(readings.feet),
        *heading_scale(readings.heading_deg),
        text_lines(g_text(readings.g), -SCALE_X - 0.15, SCALE_Y + 3.15, align=1),
        text_lines(mach_text(readings.mach), left, STATUS_Y),
        text_lines(g_text(readings.most_g), left, STATUS_Y - 0.85),
        text_lines("NAV", left, STATUS_Y - 1.7),
    ])  # fmt: skip


def on_glass(flat_deg: np.ndarray) -> np.ndarray:
    """Degrees right and up to points far ahead of the eye, in HUD axes; shape (2n, 3)."""
    x, z = np.tan(np.radians(flat_deg.reshape(-1, 2))).T
    return np.stack([x, np.ones_like(x), z], axis=1) * FAR_M


def flight_path_symbol(limited: bool) -> np.ndarray:
    """A circle with wings and a fin; a cross through it when it is held at the edge."""
    radius, wing, fin = 0.28, 0.87, 0.54  # photo
    ring = [(radius * cos(a), radius * sin(a)) for a in np.linspace(0, 2 * pi, 17)]
    parts = [lines_through(ring), _line(radius, 0, wing, 0), _line(-radius, 0, -wing, 0),
             _line(0, radius, 0, fin)]  # fmt: skip
    if limited:
        c = 0.42
        parts += [_line(-c, -c, c, c), _line(-c, c, c, -c)]
    # Always small and drawn round its own middle, so degrees can simply be scaled.
    points = np.concatenate(parts).reshape(-1, 2) * tan(radians(1.0)) * FAR_M
    return np.insert(points, 1, 0.0, axis=1)


def bar_lines(pitch_deg: int) -> np.ndarray:
    """One bar without its numbers, shape (n, 2, 2): degrees right of its middle, and above it."""
    if pitch_deg == 0:
        return np.concatenate([
            _line(side * _HORIZON_GAP_DEG, 0, side * _HORIZON_REACH_DEG, 0) for side in (-1, 1)
        ])  # fmt: skip
    climb = pitch_deg > 0
    parts = []
    for side in (-1, 1):
        inner, outer = side * BAR_INNER_DEG, side * BAR_OUTER_DEG
        parts.append(_line(inner, 0, inner, -_TAB_DEG if climb else _TAB_DEG))  # to the horizon
        # Diving: three dashes, with gaps two thirds as long.
        for start, end in [(0, 1)] if climb else [(0, 3 / 13), (5 / 13, 8 / 13), (10 / 13, 1)]:
            length = outer - inner
            parts.append(_line(inner + start * length, 0, inner + end * length, 0))
    return np.concatenate(parts)


def bar_numbers(pitch_deg: int) -> list[tuple[float, float, np.ndarray]]:
    """The number at each end of a bar: its middle, half its width, and its lines."""
    if pitch_deg == 0:
        return []
    text = str(abs(pitch_deg))
    half = text_width(text) / 2
    middles = [side * (BAR_OUTER_DEG + 0.13 + half) for side in (-1, 1)]
    return [(middle, half, text_lines(text, middle, 0, align=0.5)) for middle in middles]


def on_ladder(flat_deg: np.ndarray, pitch_deg: float, over_the_top: bool = False) -> np.ndarray:
    """Points of a bar on a globe round the eye; shape (2n, 3).

    Axes: x right, y ahead along the horizon, z straight up. over_the_top: the same bar for
    someone who faces the opposite way, but looks at it past straight up or down.
    """
    right, above = np.radians(flat_deg.reshape(-1, 2)).T
    e = pitch_deg * pi / 180 + above
    side = -1 if over_the_top else 1
    return np.stack([side * np.tan(right), side * np.cos(e), np.sin(e)], axis=1) * FAR_M


def ladder() -> tuple[np.ndarray, np.ndarray]:
    """All bars, made once and then only turned: points (n, 3), and for each its number (n, 4).

    The second array tells which number a point belongs to: the middle of that number on the
    globe, and its size as the tangent of an angle. Size 0 means a line, not a number.
    """
    points, numbers = [], []

    def add(flat, pitch, over_the_top, middle=0.0, size=0.0):
        on_globe = on_ladder(flat, pitch, over_the_top)
        centre = on_ladder(np.array([middle, 0.0]), pitch, over_the_top)[0]
        points.append(on_globe)
        numbers.append(np.tile([*centre, size], (len(on_globe), 1)))

    for pitch in range(-90 + BAR_STEP_DEG, 90, BAR_STEP_DEG):
        for over_the_top in (False, True):
            add(bar_lines(pitch), pitch, over_the_top)
            for middle, half, lines in bar_numbers(pitch):
                size = tan(radians(hypot(half, CHAR_HEIGHT_DEG / 2) + _NUMBER_MARGIN_DEG))
                add(lines, pitch, over_the_top, middle, size)
    return np.concatenate(points), np.concatenate(numbers)
