"""Where the big parts of the cockpit are, in inches from the pilot's eye when he sits upright.

x is right, y forward, z up. F16_COCKPIT.md says how good each number is.
"""

from math import atan2, cos, radians, sin, tan

from numpy import interp

from f22sim.render.f16_cockpit.solids import METRES_PER_INCH, Plane
from f22sim.render.f16_exterior import PILOT_EYE, canopy_arch, cockpit_edge

# The eye, in metres from the centre of gravity: right, forward, up. The outside model decides
# it, and the whole cockpit is placed around it.
EYE_M = PILOT_EYE
# The pilot leans his head back on the headrest, which moves the eye this far back and shows
# more of the panel. Estimated: a side-view photograph shows 3 to 4 inches of room there.
HEAD_BACK_M = 3.0 * METRES_PER_INCH


def _from_outside_model(point) -> tuple[float, float, float]:
    """The outside model's metres to this cockpit's inches."""
    x, y, z = (p - e for p, e in zip(point, EYE_M, strict=True))
    return (x / METRES_PER_INCH, (y - HEAD_BACK_M) / METRES_PER_INCH, z / METRES_PER_INCH)


# --- the HUD, for whoever draws its symbols ---
# The glass is a leaning rectangle. Symbols belong at infinity: draw a symbol for a
# direction exactly where that direction appears from the eye, and only inside the glass.
# The aircraft's nose axis (0 degrees up, 0 degrees right) is straight ahead of the eye: it is
# NOT the middle of the screen, because the camera looks down a little (see LOOK_AHEAD_DEG).
# (forward, up). The lean is estimated from side-view photographs. The height comes from a front
# photograph, where frame and glass together are 1.3 times as high as they are wide inside.
_GLASS_TOP = (20.67, 0.95)
_GLASS_BOTTOM = (22.18, -5.6)
_GLASS_HALF_WIDTH = 2.80

HUD_GLASS_CORNERS_M = tuple(  # lower left, lower right, upper right, upper left; from the eye
    (side * _GLASS_HALF_WIDTH * METRES_PER_INCH, y * METRES_PER_INCH + HEAD_BACK_M,
     z * METRES_PER_INCH)
    for side, (y, z) in (
        (-1, _GLASS_BOTTOM), (1, _GLASS_BOTTOM), (1, _GLASS_TOP), (-1, _GLASS_TOP),
    )
)  # fmt: skip
# The sill in front of the glass hides its lowest part. Symbols end here, not at the glass's edge.
_VISIBLE_BOTTOM_RAD = radians(-11.6)  # measured in our own picture: the sill starts at -11.65


def _visible_corners() -> tuple:
    left, right, upper_right, upper_left = HUD_GLASS_CORNERS_M
    slope = tan(_VISIBLE_BOTTOM_RAD)
    (_, y0, z0), (_, y1, z1) = left, upper_left
    along = (slope * y0 - z0) / ((z1 - z0) - slope * (y1 - y0))  # 0 at the bottom, 1 at the top
    y, z = y0 + along * (y1 - y0), z0 + along * (z1 - z0)
    return ((left[0], y, z), (right[0], y, z), upper_right, upper_left)


HUD_VISIBLE_CORNERS_M = _visible_corners()  # the same order
_, _HUD_LOWER, _HUD_UPPER, _ = HUD_GLASS_CORNERS_M
HUD_TOP_RAD = atan2(_HUD_UPPER[2], _HUD_UPPER[1])  # about 2.3 degrees above the nose axis
HUD_BOTTOM_RAD = atan2(_HUD_LOWER[2], _HUD_LOWER[1])  # about 12.5 degrees below it
HUD_HALF_WIDTH_RAD = atan2(_HUD_LOWER[0], _HUD_LOWER[1])  # at the bottom, the narrow end

# --- which way the pilot looks: degrees right and up from the nose axis (tuned) ---
# Ahead: as low as possible while the whole HUD glass, and the horizon in level flight, stay
# in view on a 16:9 screen with a 70 degree field of view.
LOOK_AHEAD_DEG = (0.0, -17.5)
LOOK_AT_PANEL_DEG = (0.0, -34.0)
# To the right; the left is the mirror image.
LOOK_ASIDE_DEG = (75.0, -20.0)
LOOK_AT_CONSOLE_DEG = (45.0, -52.0)
LOOK_BACK_DEG = (155.0, -5.0)
# To see past the headrest he also moves his head: inches to that side, forward and up. It
# starts when he looks this far round, and is complete at the second angle.
LEAN_INCHES = (7.0, 2.0, 0.5)
LEAN_BETWEEN_DEG = (85.0, 145.0)


def _leaning(origin, lean_deg: float) -> Plane:
    """A panel facing the pilot, with its top edge leaning away by this much."""
    lean = radians(lean_deg)
    return Plane(origin, (1, 0, 0), (0, sin(lean), cos(lean)))


MAIN_PANEL = _leaning((0, 26.5, -10.2), 17)
HUD_FACE = _leaning((0, 21.5, -7.0), 15)
PEDESTAL = _leaning((0, 23.35, -20.45), 36)
SCOPE = _leaning((0, 20.35, -23.0), 40)
LEFT_AUXILIARY = _leaning((-10.9, 23.0, -20.4), 50)
RIGHT_AUXILIARY = _leaning((10.9, 23.4, -20.0), 53)
CONSOLE_HEIGHT = -27.6
LEFT_CONSOLE = Plane((-10.9, 14.7, CONSOLE_HEIGHT), (1, 0, 0), (0, 1, 0))
RIGHT_CONSOLE = Plane((10.9, 8.2, CONSOLE_HEIGHT), (1, 0, 0), (0, 1, 0))
STICK = Plane((11.7, 10.9, CONSOLE_HEIGHT), (1, 0, 0), (0, 1, 0))
THROTTLE = Plane((-14.6, 6.4, CONSOLE_HEIGHT + 1.0), (1, 0, 0), (0, 1, 0))

# The edge of the open cockpit on the right side, back to front. The outside model decides it.
SILL = tuple(_from_outside_model(p) for p in reversed(cockpit_edge()))
CANOPY_ARCH = tuple(tuple(_from_outside_model(p) for p in edge) for edge in canopy_arch())


def sill_at(y: float) -> tuple[float, float]:
    """(x, z) of the cockpit's right edge, this far ahead of the pilot."""
    ys = [p[1] for p in SILL]
    return tuple(float(interp(y, ys, [p[i] for p in SILL])) for i in (0, 2))
