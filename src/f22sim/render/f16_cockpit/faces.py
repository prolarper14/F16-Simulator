"""Paints the instrument faces and switch panels of an early F-16A.

Positions on the main panel are inches from the centre line (u, to the right) and from the
panel's top edge (v, upwards, so always negative). They were scaled from public photographs
of a museum F-16A; see F16_COCKPIT.md. Nothing is copied from a photograph: every mark
below is drawn by the program.
"""

from math import cos, radians, sin

import numpy as np

from f22sim.render.f16_cockpit import gauges
from f22sim.render.f16_cockpit.canvas import BLACK, WHITE, Canvas

GREY = (0.33, 0.36, 0.385)  # the dark gull grey of the early instrument panel (by eye)
PANEL_BLACK = (0.105, 0.107, 0.113)
RIM = (0.15, 0.153, 0.16)
RED = (0.75, 0.05, 0.04)
SKY = (0.52, 0.58, 0.63)
EARTH = (0.27, 0.16, 0.09)
SCOPE = (0.012, 0.05, 0.028)
SCOPE_LINE = (0.16, 0.36, 0.22)
WINDOW = (0.012, 0.012, 0.014)

# --- where things are on the main panel ---
AIRSPEED = (-1.82, -8.85)
ATTITUDE = (1.80, -8.85)
STANDBY = (5.35, -1.60)
FUEL_FLOW = (7.92, -1.97)
CLIMB = (5.30, -4.40)
ALPHA = (4.74, -7.50)
RPM = (8.47, -5.82)
FTIT = (8.47, -8.12)
NOZZLE = (10.52, -6.56)
OIL = (10.72, -5.02)
FUEL = (10.62, -8.62)
SCOPE_CENTRE = (-5.94, -2.10)
STORES = (-7.09, -7.00)
# On the centre pedestal, from the middle of its own top edge.
ALTIMETER = (-1.82, -1.92)
# Left, bottom, right, top of the altitude and pressure windows, from the dial's middle.
ALTIMETER_WINDOWS = ((-0.95, -0.20, 0.51, 0.26), (0.02, -0.59, 0.68, -0.35))
HEADING = (1.82, -1.92)
# On the right auxiliary panel, from the middle of its top edge.
CLOCK = (1.7, -12.0)
CABIN = (1.7, -9.2)


def _ticks(c: Canvas, x, y, radius, scale, values, length, width=0.035, colour=WHITE) -> None:
    for value in values:
        a = scale.angle_deg(value)
        c.line([c.at_angle(x, y, radius, a), c.at_angle(x, y, radius - length, a)], width, colour)


def _labels(c: Canvas, x, y, radius, scale, labels, height) -> None:
    for value, words in labels.items():
        c.text(words, *c.at_angle(x, y, radius, scale.angle_deg(value)), height, weight=0.17)


def _dial(c: Canvas, x, y, radius) -> None:
    c.disc(x, y, radius + 0.13, RIM)
    c.ring(x, y, radius + 0.09, 0.03, (0.14, 0.14, 0.15))
    c.disc(x, y, radius, BLACK)


def _bezel(c: Canvas, x, y, width, height) -> None:
    c.rect(x, y, width + 0.04, height + 0.04, (0.02, 0.02, 0.02), 0.12)
    c.rect(x, y, width, height, PANEL_BLACK, 0.12)
    for sx in (-1, 1):
        for sy in (-1, 1):
            c.screw(x + sx * (width / 2 - 0.2), y + sy * (height / 2 - 0.2), 0.10)


def _between(first, last, step):
    return np.arange(first, last + step / 2, step)


# --- main panel ---


def main_panel() -> Canvas:
    c = Canvas(-13.6, 0.3, 26.0, 11.3, 76, GREY)
    _threat_display(c)
    _stores_panel(c)
    _arming_strip(c)
    _airspeed(c)
    _attitude_case(c)
    _right_instruments(c)
    _engine_dials(c)
    for u, v in ((-3.95, -0.2), (-3.95, -10.4), (3.8, -10.4), (3.95, -0.15), (11.6, -4.0),
                 (6.9, -9.6), (9.5, -9.7), (9.6, -7.1)):  # fmt: skip
        c.screw(u, v)
    return c


def _threat_display(c: Canvas) -> None:
    u, v = SCOPE_CENTRE
    _bezel(c, u, v, 3.6, 3.6)
    c.text("INT", u - 1.5, v + 0.95, 0.13)
    c.disc(u - 1.45, v + 1.35, 0.14, (0.42, 0.43, 0.44))
    c.disc(u, v, 1.56, (0.02, 0.02, 0.02))
    c.disc(u, v, 1.50, SCOPE)
    for radius in (0.27, 0.82):
        c.ring(u, v, radius, 0.025, SCOPE_LINE)
    for angle in range(0, 360, 15):
        inner = 0.27 if angle % 90 == 0 else 1.18 if angle % 45 == 0 else 1.34
        c.line([c.at_angle(u, v, inner, angle), c.at_angle(u, v, 1.48, angle)], 0.022, SCOPE_LINE)
    # The warning lights that belong to it, unlit.
    c.polygon([(-10.2, -4.0), (-7.80, -4.0), (-7.80, -0.9), (-8.5, -0.9)], PANEL_BLACK)
    for x, y, words in (
        (-8.18, -1.75, "HANDOFF"), (-9.0, -2.50, "LAUNCH"), (-8.18, -2.50, "MODE"),
        (-9.72, -3.25, "SHIP"), (-9.0, -3.25, "SYS TEST"), (-8.18, -3.25, "T"),
    ):  # fmt: skip
        c.rect(x, y, 0.70, 0.66, (0.085, 0.088, 0.09), 0.04)
        c.rect(x, y, 0.62, 0.58, (0.035, 0.036, 0.038), 0.03)
        c.text(words, x, y, 0.085, (0.33, 0.34, 0.33))
    c.text("THREAT WARNING", -8.95, -3.72, 0.12)
    c.text("PRIME", -8.95, -3.89, 0.10)


def _stores_panel(c: Canvas) -> None:
    """The stores control panel: a display with buttons on both sides."""
    u, v = STORES
    _bezel(c, u, v, 6.2, 5.5)
    for x, words in ((-1.3, "AAM"), (-0.35, "A-G"), (0.6, "GUN"), (1.6, "SEL JETT")):
        c.text(words, u + x, v + 2.52, 0.13)
        c.disc(u + x, v + 2.12, 0.24, (0.02, 0.02, 0.02))
        c.disc(u + x, v + 2.12, 0.20, (0.80, 0.81, 0.78))
    c.text("DIS LTS", u - 2.25, v + 2.52, 0.13)
    c.text("BRT", u - 1.85, v + 1.82, 0.10)
    c.rect(u, v - 0.12, 4.6, 3.55, (0.018, 0.019, 0.019))
    for row in range(5):
        y = v + 1.27 - row * 0.70
        c.rect(u, y, 4.5, 0.62, (0.040, 0.041, 0.040))
        for side in (-1, 1):
            x = u + side * 2.66
            c.rect(x, y, 0.48, 0.48, (0.012, 0.012, 0.012), 0.05)
            c.rect(x, y, 0.36, 0.36, (0.10, 0.10, 0.105), 0.03)
            c.ring(x, y, 0.09, 0.03, WHITE)
            for dx, dy in ((1, 1), (1, -1)):
                c.line([(x - 0.14 * dx, y - 0.14 * dy), (x + 0.14 * dx, y + 0.14 * dy)], 0.025,
                       WHITE)  # fmt: skip
    for i, words in enumerate(("INV", "STEP", "SHIFT", "LOAD", "CLEAR")):
        x = u - 1.95 + i * 0.97
        c.rect(x, v - 2.35, 0.86, 0.50, (0.012, 0.012, 0.012), 0.05)
        c.rect(x, v - 2.35, 0.76, 0.40, (0.075, 0.075, 0.08), 0.05)
        c.text(words, x, v - 2.35, 0.155)


def _arming_strip(c: Canvas) -> None:
    c.rect(-12.35, -7.0, 2.15, 7.2, PANEL_BLACK, 0.2)
    c.text("IFF IDENT", -12.2, -4.3, 0.12)
    c.line([(-13.0, -6.0), (-11.7, -6.0)], 0.03, WHITE)
    c.text("LASER ARM", -12.5, -6.25, 0.12)
    c.text("OFF", -12.5, -7.15, 0.11)
    c.text("ALT REL", -11.85, -6.95, 0.12)
    c.text("MASTER ARM", -12.3, -8.35, 0.12)
    c.text("OFF", -11.75, -8.85, 0.11)
    c.text("SIMULATE", -12.3, -9.4, 0.11)


def _airspeed(c: Canvas) -> None:
    c.rect(0.0, -8.85, 7.35, 3.75, GREY)
    u, v = AIRSPEED
    scale = gauges.AIRSPEED_KNOTS
    _bezel(c, u, v, 3.55, 3.6)
    _dial(c, u, v, 1.53)
    _ticks(c, u, v, 1.50, scale, _between(100, 200, 10), 0.13, 0.028)
    _ticks(c, u, v, 1.50, scale, _between(200, 400, 10), 0.13, 0.028)
    _ticks(c, u, v, 1.50, scale, _between(400, 850, 50), 0.13, 0.028)
    _ticks(c, u, v, 1.50, scale, (100, 150, 200, 300, 400, 500, 600, 700, 800), 0.24, 0.042)
    names = {100: "1", 150: "15", 200: "2", 300: "3", 400: "4", 500: "5", 600: "6", 700: "7"}
    _labels(c, u, v, 1.17, scale, {**names, 800: "8"}, 0.22)
    c.text("KNOTS", u - 0.03, v + 1.30, 0.10)
    c.text("X100", u - 0.03, v + 1.16, 0.09)
    # The index marker at the rim, which the pilot sets with the knob. Fixed here, at 400.
    a = scale.angle_deg(400)
    tip = [c.at_angle(u, v, 1.28, a), c.at_angle(u, v, 1.52, a - 4), c.at_angle(u, v, 1.52, a + 4)]
    c.polygon(tip, (0.05, 0.55, 0.25))


def _attitude_case(c: Canvas) -> None:
    u, v = ATTITUDE
    _bezel(c, u, v, 3.55, 3.6)
    c.disc(u, v, 1.50, (0.018, 0.018, 0.020))
    for angle in (150, 160, 170, 190, 200, 210, 120, 240, 90, 270):  # bank marks
        long = 0.20 if angle % 30 == 0 else 0.12
        c.line([c.at_angle(u, v, 1.16, angle), c.at_angle(u, v, 1.16 + long, angle)], 0.04, WHITE)
    c.polygon([(u, v - 1.17), (u - 0.09, v - 1.36), (u + 0.09, v - 1.36)], WHITE)
    # Marks for the turn needle, and the tube of the slip ball. Needle and ball are moving parts.
    for dx in (-0.30, 0.0, 0.30):
        c.rect(u + dx, v - 1.44, 0.16, 0.05, WHITE)
    c.rect(u, v - 1.63, 0.72, 0.13, (0.55, 0.55, 0.52), 0.05)
    for dx in (-0.09, 0.09):
        c.line([(u + dx, v - 1.57), (u + dx, v - 1.69)], 0.02, (0.02, 0.02, 0.02))
    for y in (-0.9, -0.45, 0.45, 0.9):
        c.disc(u - 1.38, v + y, 0.035, WHITE)
    c.line([(u - 1.48, v), (u - 1.28, v)], 0.04, WHITE)


def _right_instruments(c: Canvas) -> None:
    u, v = STANDBY
    _bezel(c, u, v, 2.65, 2.65)
    c.disc(u, v, 1.20, RIM)
    c.disc(u, v, 1.10, (0.05, 0.045, 0.04))
    for angle in (150, 160, 170, 190, 200, 210, 120, 240, 90, 270):
        c.line([c.at_angle(u, v, 0.88, angle), c.at_angle(u, v, 1.05, angle)], 0.04, WHITE)
    c.polygon([(u, v - 0.87), (u - 0.07, v - 1.04), (u + 0.07, v - 1.04)], WHITE)

    u, v = CLIMB
    scale = gauges.CLIMB_1000_FPM
    _bezel(c, u, v, 2.65, 2.65)
    c.disc(u, v, 1.08, BLACK)
    for sign in (-1, 1):
        _ticks(c, u, v, 1.05, scale, sign * _between(0, 1, 0.1), 0.10, 0.022)
        _ticks(c, u, v, 1.05, scale, sign * _between(1, 6, 0.5), 0.12, 0.026)
        _ticks(c, u, v, 1.05, scale, sign * np.array((0, 0.5, 1, 2, 4, 6)), 0.18, 0.036)
        _labels(c, u, v, 0.75, scale, {sign * 0.5: ".5", sign * 1: "1", sign * 2: "2",
                                       sign * 4: "4"}, 0.17)  # fmt: skip
    c.text("0", u - 0.74, v, 0.17)
    c.text("6", u + 0.74, v, 0.17)
    c.text("CLIMB", u, v + 0.36, 0.13)
    c.text("1000 FT PER MIN", u, v + 0.20, 0.062)
    c.text("UP", u - 0.45, v + 0.13, 0.075)
    c.text("DOWN", u - 0.42, v - 0.13, 0.075)

    u, v = ALPHA
    _bezel(c, u, v, 1.62, 3.45)
    for i, letter in enumerate("AOA DEG"):
        c.text(letter, u - 0.68, v + 0.65 - 0.17 * i, 0.12)
    c.rect(u, v + 0.05, 1.18, 2.40, (0.10, 0.10, 0.11), 0.06)
    c.rect(u, v + 0.05, 1.10, 2.32, WINDOW, 0.04)

    u, v = 6.47, -7.50  # instrument mode selector
    _bezel(c, u, v, 1.78, 3.45)
    c.text("MODE", u, v + 1.50, 0.13)
    for x, y, words in ((-0.62, 1.02, "ILS"), (-0.62, 0.86, "TCN"), (-0.14, 1.30, "TCN"),
                        (0.28, 1.30, "NAV"), (0.62, 1.02, "ILS"), (0.62, 0.86, "NAV")):  # fmt: skip
        c.text(words, u + x, v + y, 0.095)
    c.text("HDG", u, v - 0.38, 0.12)
    c.text("PUSH", u, v - 1.42, 0.11)
    for i, letter in enumerate("INSTR"):
        c.text(letter, u - 0.74, v - 0.1 - 0.17 * i, 0.11)

    # Spare radio frequency display, and the marker beacon light.
    c.rect(8.95, -3.92, 3.45, 1.25, (0.02, 0.02, 0.02), 0.08)
    c.rect(8.95, -3.85, 3.35, 1.02, PANEL_BLACK, 0.06)
    c.rect(8.95, -3.85, 2.65, 0.66, WINDOW, 0.05)
    c.text("FREQ", 7.93, -3.66, 0.11)
    c.disc(6.98, -5.20, 0.32, (0.02, 0.02, 0.02))
    c.disc(6.98, -5.20, 0.20, (0.80, 0.81, 0.78))
    c.disc(4.15, -9.75, 0.26, (0.45, 0.36, 0.22))
    c.disc(4.15, -9.75, 0.17, (0.05, 0.05, 0.05))


def _engine_dials(c: Canvas) -> None:
    u, v = FUEL_FLOW
    _dial(c, u, v, 1.03)
    scale = gauges.FUEL_FLOW_1000_PPH
    _ticks(c, u, v, 1.0, scale, _between(0, 80, 2), 0.10, 0.022)
    _ticks(c, u, v, 1.0, scale, _between(0, 80, 10), 0.17, 0.036)
    _labels(c, u, v, 0.68, scale, {n: str(n) for n in range(0, 81, 10)}, 0.155)
    c.text("FUEL FLOW", u, v - 0.22, 0.095)
    c.text("PPH X 1000", u, v - 0.35, 0.06)
    c.rect(u + 0.02, v + 0.42, 0.98, 0.30, WINDOW)
    c.text("00", u + 0.32, v + 0.42, 0.20)

    u, v = RPM
    _dial(c, u, v, 1.03)
    scale = gauges.RPM_PERCENT
    _ticks(c, u, v, 1.0, scale, _between(0, 60, 5), 0.10, 0.026)
    _ticks(c, u, v, 1.0, scale, _between(60, 100, 1), 0.10, 0.022)
    _ticks(c, u, v, 1.0, scale, (0, 20, 40, 60, 70, 80, 90, 100), 0.17, 0.036)
    _labels(c, u, v, 0.68, scale, {n: str(n) for n in (0, 20, 40, 60, 70, 80, 90, 100)}, 0.155)
    c.text("RPM", u, v + 0.40, 0.13)
    c.text("PERCENT", u, v + 0.25, 0.085)

    u, v = FTIT
    _dial(c, u, v, 1.03)
    scale = gauges.FTIT_100C
    _ticks(c, u, v, 1.0, scale, _between(2, 7, 0.5), 0.10, 0.024)
    _ticks(c, u, v, 1.0, scale, _between(7, 10, 0.1), 0.10, 0.020)
    _ticks(c, u, v, 1.0, scale, _between(10, 12, 0.5), 0.10, 0.024)
    _ticks(c, u, v, 1.0, scale, range(2, 13), 0.17, 0.036)
    _ticks(c, u, v, 1.0, scale, (9.8,), 0.20, 0.05, RED)
    _labels(c, u, v, 0.70, scale, {n: str(n) for n in range(2, 13)}, 0.15)
    c.text("FTIT", u, v + 0.38, 0.13)
    c.text("C X 100", u, v + 0.23, 0.085)

    u, v = NOZZLE
    _dial(c, u, v, 0.78)
    scale = gauges.NOZZLE_PERCENT
    _ticks(c, u, v, 0.75, scale, _between(0, 100, 10), 0.09, 0.028)
    _ticks(c, u, v, 0.75, scale, _between(0, 100, 20), 0.14, 0.036)
    _labels(c, u, v, 0.48, scale, {n: str(n) for n in range(0, 101, 20)}, 0.125)
    c.text("NOZ POS", u, v + 0.56, 0.105)
    c.text("PCT OPEN", u, v + 0.42, 0.07)

    u, v = OIL
    _dial(c, u, v, 0.54)
    scale = gauges.OIL_PSI
    _ticks(c, u, v, 0.52, scale, _between(0, 100, 10), 0.09, 0.024)
    _labels(c, u, v, 0.32, scale, {n: str(n) for n in (0, 40, 60, 80, 100)}, 0.085)
    c.text("OIL", u - 0.02, v - 0.20, 0.08)

    u, v = FUEL
    _dial(c, u, v, 1.15)
    scale = gauges.FUEL_100_LB
    _ticks(c, u, v, 1.12, scale, _between(0, 42, 1), 0.10, 0.022)
    _ticks(c, u, v, 1.12, scale, _between(0, 40, 5), 0.17, 0.036)
    _labels(c, u, v, 0.80, scale, {n: str(n) for n in range(0, 36, 5)}, 0.155)
    c.text("FUEL", u - 0.25, v - 0.18, 0.12)
    c.text("LBS X 100", u - 0.32, v - 0.32, 0.07)
    c.rect(u - 0.30, v - 0.62, 0.98, 0.28, WINDOW)
    c.text("00", u - 0.01, v - 0.62, 0.19)
    c.text("TOTAL LBS", u - 0.30, v - 0.85, 0.07)


# --- parts that move ---


MACH_DISC_RADIUS = 0.98
MACH_WINDOW_DEG = 37  # to each side of the pointer (tuned: always shows a whole number)


def mach_disc() -> Canvas:
    """The inner disc of the airspeed dial. Only a slice beside the pointer is visible."""
    r = MACH_DISC_RADIUS
    c = Canvas(-r, r, 2 * r, 2 * r, 120, (0.090, 0.093, 0.098))
    scale = gauges.MACH
    _ticks(c, 0, 0, r, scale, _between(0.3, 2.1, 0.05), 0.05, 0.016)
    _ticks(c, 0, 0, r, scale, _between(0.3, 2.1, 0.1), 0.09, 0.028)
    for tenth in range(4, 21, 2):
        angle = scale.angle_deg(tenth / 10)
        words = f"{tenth / 10:.1f}" if tenth >= 10 else f".{tenth}"
        c.text(words, *c.at_angle(0, 0, 0.75, angle), 0.21, weight=0.17, turn_deg=angle)
    return c


def mach_mask() -> Canvas:
    """The dark plate that turns with the pointer. The Mach number shows through its gap."""
    r = MACH_DISC_RADIUS
    c = Canvas(-r, r, 2 * r, 2 * r, 90, (0.045, 0.046, 0.050))
    c.text("MACH", *c.at_angle(0, 0, 0.68, -68), 0.15, turn_deg=-50)
    c.text("NO.", *c.at_angle(0, 0, 0.68, 58), 0.13, turn_deg=45)
    return c


def number_wheel(hatched_zero=False) -> Canvas:
    """0 to 9 on a strip. 0 is at the bottom, and the picture repeats.

    The altimeter's first wheel has stripes in place of 0: a warning of low altitude.
    """
    c = Canvas(0, 10, 0.62, 10, 44, WINDOW)
    if hatched_zero:
        for i in range(-3, 4):
            c.line([(0.06, 0.22 + 0.2 * i), (0.56, 0.72 + 0.2 * i)], 0.07, WHITE)
        c.rect(0.31, 0.08, 0.62, 0.16, WINDOW)
        c.rect(0.31, 1.46, 0.62, 1.2, WINDOW)
    for digit in range(1 if hatched_zero else 0, 10):
        c.text(str(digit), 0.31, digit + 0.5, 0.72, weight=0.16)
    return c


ALPHA_TAPE_DEG = 40.0  # the tape runs from minus this to plus this
ALPHA_DEG_PER_INCH = 5 / 0.52


def alpha_tape() -> Canvas:
    height = 2 * ALPHA_TAPE_DEG / ALPHA_DEG_PER_INCH
    c = Canvas(-0.55, height / 2, 1.1, height, 90, WINDOW)
    for degree in range(-40, 41):
        y = degree / ALPHA_DEG_PER_INCH
        if degree % 5 == 0:
            for side in (-1, 1):
                c.line([(side * 0.42, y), (side * 0.20, y)], 0.035, WHITE)
            c.text(str(abs(degree)), 0, y, 0.19, weight=0.17)
            if degree < 0:
                c.text("-", -0.17, y, 0.14)
        else:
            c.line([(-0.13, y), (0.13, y)], 0.022, WHITE)
    return c


BALL_TOP_DEG, BALL_SIDE_DEG = 130.0, 45.0  # how much of the attitude ball is painted
BALL_SEEN_DEG = 33.0  # from the middle to the edge; scaled from photographs, roughly


def attitude_ball() -> Canvas:
    """The painted ball, unrolled. One unit is one degree of pitch.

    It goes on past straight up and straight down, where everything is upside down.
    """
    c = Canvas(-BALL_SIDE_DEG, BALL_TOP_DEG, 2 * BALL_SIDE_DEG, 2 * BALL_TOP_DEG, 5, SKY)
    c.pixels[c.pixels.shape[0] // 2 :] = EARTH
    c.line([(-BALL_SIDE_DEG, 0), (BALL_SIDE_DEG, 0)], 1.1, WHITE)
    for place in range(-120, 121, 10):
        ink = (0.03, 0.03, 0.03) if place > 0 else WHITE
        shown = min(abs(place), 180 - abs(place))
        turn = 180.0 if abs(place) > 90 else 0.0
        if shown == 90:
            c.disc(0, place, 2.5, ink)
        elif shown:
            half = 17 if shown % 30 == 0 else 13
            c.line([(-half, place), (half, place)], 0.7, ink)
        if shown and shown % 30 == 0 and shown < 90:
            for side in (-1, 1):
                c.text(str(shown), side * 23, place, 6.5, ink, weight=0.17, turn_deg=turn)
        if shown == 20:
            words = "CLIMB" if place > 0 else "DIVE"
            y = place - (5 if place > 0 else -5) * (1 if shown == abs(place) else -1)
            c.text(words, 0, y, 7.0, ink, weight=0.17, turn_deg=turn)
    return c


def compass_card() -> Canvas:
    """The turning rose of the horizontal situation indicator."""
    c = Canvas(-1.3, 1.3, 2.6, 2.6, 90, BLACK)
    for degree in range(0, 360, 5):
        length = 0.17 if degree % 10 == 0 else 0.10
        c.line([c.at_angle(0, 0, 1.26, degree), c.at_angle(0, 0, 1.26 - length, degree)], 0.028,
               WHITE)  # fmt: skip
        if degree % 30 == 0:
            words = {0: "N", 90: "E", 180: "S", 270: "W"}.get(degree, str(degree // 10))
            c.text(words, *c.at_angle(0, 0, 0.94, degree), 0.20, weight=0.17, turn_deg=degree)
    return c


def standby_compass() -> Canvas:
    """The strip round the magnetic compass: 60 degrees fill the window's 1.5 inches."""
    c = Canvas(0, 0.3, 9.0, 0.6, 60, (0.03, 0.03, 0.03))
    for degree in range(0, 360, 5):
        # Seen from outside, the numbers of a compass grow to the left. The real card is
        # like that too, because the pilot looks at its near side.
        x = (360 - degree) % 360 / 40
        for shift in (0, 9.0):
            c.line([(x + shift, -0.28), (x + shift, -0.10 if degree % 10 == 0 else -0.18)], 0.025,
                   WHITE)  # fmt: skip
            if degree % 30 == 0:
                words = {0: "N", 90: "E", 180: "S", 270: "W"}.get(degree, str(degree // 10))
                c.text(words, x + shift, 0.08, 0.22, weight=0.17)
    return c


# --- HUD control panel, pedestal ---


def hud_panel() -> Canvas:
    """The control panel below the HUD glass. Coordinates from its upper middle."""
    c = Canvas(-3.05, 0, 6.1, 5.75, 90, PANEL_BLACK)
    for x in (-2.6, 2.6):
        for y in (-0.45, -5.3):
            c.screw(x, y)
    c.text("HUD", -1.65, -0.72, 0.17)
    c.text("W/SPAN", 0.05, -0.30, 0.17)
    c.text("STBY RET", 1.75, -0.72, 0.17)
    for x in (-1.65, 1.75):
        c.text("OFF", x - 0.50, -1.88, 0.13)
        c.text("BRT", x + 0.52, -1.88, 0.13)
    spans = (20, 22, 24, 26, 28, 30, 32, 36, 40, 46, 54, 64, 74, 94, 120)
    for i, span in enumerate(spans):
        angle = -145 + i * 290 / 14
        c.line([c.at_angle(0.05, -1.28, 0.50, angle), c.at_angle(0.05, -1.28, 0.58, angle)], 0.025,
               WHITE)  # fmt: skip
        c.text(str(span), *c.at_angle(0.05, -1.28, 0.75, angle), 0.115)
    for x, top, side, bottom in (
        (-1.90, "ATT/FPM", "FPM", "OFF"), (-0.70, "EM-H/VV", "VAH", "OFF"),
        (0.50, "DRIFT C/O", "NORM", "TEST"), (1.68, "DAY", "AUTO BRT", "NIGHT"),
    ):  # fmt: skip
        c.text(top, x, -2.24, 0.12)
        c.text(side, x + 0.20, -2.58, 0.11, align="left")
        c.text(bottom, x, -2.94, 0.12)
    c.rect(-1.55, -3.25, 0.24, 0.40, (0.75, 0.75, 0.72), 0.04)
    c.text("FILTER", -1.55, -3.64, 0.13)
    c.text("DAY", -1.85, -4.75, 0.12)
    c.text("NIGHT", -1.15, -4.75, 0.12)
    c.text("WARN", -0.45, -3.30, 0.12)
    c.text("RESET", -0.45, -3.95, 0.12)
    c.text("CAS", -0.45, -4.33, 0.12)
    c.text("TAS", -0.22, -4.62, 0.11, align="left")
    c.text("GND SPD", -0.45, -4.95, 0.12)
    c.text("CAMERA", 0.62, -4.33, 0.12)
    c.text("OFF", 0.85, -4.62, 0.11, align="left")
    c.text("AUTO", 0.62, -4.95, 0.12)
    c.rect(2.35, -3.15, 0.60, 0.34, WINDOW, 0.03)
    c.text("000", 2.35, -3.15, 0.22, weight=0.17)
    c.text("MILS", 2.35, -3.48, 0.12)
    c.text("DEPR", 2.0, -4.95, 0.12)
    return c


def pedestal() -> Canvas:
    """Altimeter and horizontal situation indicator."""
    c = Canvas(-3.72, 0, 7.44, 3.95, 90, GREY)
    u, v = ALTIMETER
    _bezel(c, u, v, 3.55, 3.6)
    _dial(c, u, v, 1.53)
    for i in range(50):
        length = 0.22 if i % 5 == 0 else 0.11
        c.line([c.at_angle(u, v, 1.50, i * 7.2), c.at_angle(u, v, 1.50 - length, i * 7.2)],
               0.042 if i % 5 == 0 else 0.026, WHITE)  # fmt: skip
        if i % 5 == 0:
            c.text(str(i // 5), *c.at_angle(u, v, 1.10, i * 7.2), 0.25, weight=0.17)
    c.text("ALT", u + 0.35, v + 0.55, 0.16)
    c.rect(u - 0.22, v + 0.03, 1.46, 0.46, WINDOW)
    c.text("00", u + 0.32, v + 0.03, 0.22, weight=0.17)
    c.rect(u + 0.35, v - 0.47, 0.66, 0.24, WINDOW)
    c.text("29.92", u + 0.35, v - 0.47, 0.13)  # standard pressure

    u, v = HEADING
    _bezel(c, u, v, 3.55, 3.6)
    c.rect(u - 1.18, v + 1.30, 0.72, 0.28, WINDOW)
    c.stripes(u - 1.18, v + 1.30, 0.66, 0.22)
    c.text("MILES", u - 1.18, v + 1.06, 0.10)
    c.rect(u + 1.18, v + 1.30, 0.72, 0.28, WINDOW)
    c.text("000", u + 1.18, v + 1.30, 0.20)
    c.text("COURSE", u + 1.18, v + 1.06, 0.10)
    c.disc(u, v - 0.12, 1.34, RIM)
    for angle in range(45, 360, 45):
        c.line([c.at_angle(u, v - 0.12, 1.29, angle), c.at_angle(u, v - 0.12, 1.42, angle)], 0.035,
               WHITE)  # fmt: skip
    return c


def radar_scope() -> Canvas:
    """The radar and electro-optical display, switched off, and its frame."""
    c = Canvas(-3.72, 0, 7.44, 7.0, 64, PANEL_BLACK)
    c.rect(0, -3.6, 6.5, 6.7, (0.07, 0.072, 0.078), 0.35)
    c.rect(0, -3.45, 5.0, 4.85, (0.015, 0.016, 0.016), 0.45)
    c.rect(0, -3.45, 4.75, 4.60, (0.020, 0.075, 0.045), 0.42)
    for x, y, words in ((-1.9, -0.45, "GAIN"), (-1.9, -0.64, "SYM"), (1.9, -0.45, "INTENSITY"),
                        (1.9, -0.64, "CONTRAST")):  # fmt: skip
        c.text(words, x, y, 0.13)
    for x in (-2.85, 2.85):
        for y in (-0.6, -2.4, -6.4):
            c.screw(x, y)
    c.rect(0, -6.45, 1.4, 0.40, (0.02, 0.05, 0.04), 0.05)
    return c


# --- the auxiliary panels ---


def _switch_labels(c: Canvas, x, y, title, up="", down="", height=0.12) -> None:
    c.text(title, x, y + 0.62, height)
    if up:
        c.text(up, x, y + 0.42, height * 0.9)
    if down:
        c.text(down, x, y - 0.42, height * 0.9)


def left_auxiliary() -> Canvas:
    """Landing gear panel. Coordinates from the middle of its top edge."""
    c = Canvas(-3.6, 0, 7.2, 10.5, 60, PANEL_BLACK)
    c.text("EMER STORES", -1.95, -0.55, 0.16)
    c.text("JETTISON", -1.95, -0.80, 0.16)
    c.stripes(-1.95, -1.85, 1.55, 1.55)
    c.disc(-1.95, -1.85, 0.66, (0.03, 0.03, 0.035))
    # The outline of the aircraft, with one light for each wheel.
    line = [(0.05, -1.0), (0.10, -1.9), (-0.75, -2.3), (-0.75, -2.55), (0.10, -2.5), (0.10, -3.0),
            (-0.35, -3.3), (-0.35, -3.45), (0.30, -3.35)]  # fmt: skip
    c.line(line, 0.035, WHITE)
    c.line([(0.60 - x, y) for x, y in line], 0.035, WHITE)
    for i, letter in enumerate("WHEELS"):
        c.text(letter, 0.30, -1.55 - 0.24 * i, 0.16)
    for x, y in ((0.30, -0.95), (-0.25, -1.75), (0.85, -1.75)):
        c.disc(x, y, 0.27, (0.02, 0.02, 0.02))
        c.disc(x, y, 0.22, (0.02, 0.055, 0.03))
    c.stripes(2.25, -0.85, 1.15, 0.75)
    c.rect(2.25, -0.62, 0.72, 0.24, PANEL_BLACK)
    c.text("HOOK", 2.25, -0.62, 0.16)
    c.text("UP", 2.85, -1.15, 0.13)
    c.text("DN", 2.85, -1.75, 0.13)
    _switch_labels(c, -2.3, -4.35, "BRAKES", "CHAN 1", "CHAN 2", 0.15)
    _switch_labels(c, -0.8, -4.35, "PARKING BRAKE", "ANTI-SKID", "OFF", 0.13)
    c.text("DN LOCK REL", 0.85, -4.05, 0.13)
    c.stripes(0.85, -4.85, 1.05, 1.05)
    c.text("HORN", -2.3, -6.05, 0.15)
    c.text("SILENCER", -2.3, -6.27, 0.15)
    _switch_labels(c, -0.6, -6.75, "LIGHTS", "LANDING", "TAXI", 0.15)
    c.text("LG", 1.75, -2.6, 0.18)
    c.text("UP", 2.45, -2.35, 0.16)
    c.text("DN", 2.45, -7.05, 0.16)
    c.rect(2.45, -4.7, 0.70, 4.2, (0.012, 0.012, 0.013), 0.1)
    # Speed brake position. The word window is a separate, moving part.
    c.text("SPEED BRAKE", -2.2, -7.75, 0.14)
    c.disc(-2.2, -8.6, 0.68, RIM)
    c.disc(-2.2, -8.6, 0.60, BLACK)
    _switch_labels(c, 0.0, -8.75, "STORES CONFIG", "CAT I", "CAT III", 0.13)
    _switch_labels(c, 1.9, -8.75, "GND JETT", "ENABLE", "OFF", 0.13)
    for x in (-3.35, 3.35):
        for y in (-0.25, -5.3, -10.2):
            c.screw(x, y)
    return c


CAUTIONS = (  # caution light panel, row by row
    ("FLT CONT SYS", "ELEC SYS", "EQUIP HOT"), ("LE FLAPS", "SEC", "RADAR ALT"),
    ("OVERHEAT", "FWD FUEL LOW", "ANTI SKID"), ("ENGINE FAULT", "AFT FUEL LOW", "HOOK"),
    ("AVIONICS", "OXY LOW", "NWS FAIL"), ("INLET ICING", "CABIN PRESS", "SEAT NOT ARMED"),
)  # fmt: skip
CAUTION_ORIGIN = (-1.75, -4.75)  # the first light, on the right auxiliary panel
CAUTION_STEP = (1.12, 0.52)


def right_auxiliary() -> Canvas:
    """Standby compass, hydraulic pressure, caution lights, oxygen, cabin pressure and clock."""
    c = Canvas(-3.6, 0, 7.2, 13.6, 60, PANEL_BLACK)
    u, v = -1.6, -1.45
    c.rect(u, v, 2.7, 2.3, (0.02, 0.02, 0.02), 0.2)
    c.rect(u, v, 2.6, 2.2, (0.055, 0.056, 0.06), 0.2)
    c.rect(u, v, 1.75, 0.95, WHITE, 0.25)
    c.rect(u, v, 1.67, 0.87, WINDOW, 0.22)
    c.text("HYD PRESS", 1.45, -0.55, 0.14)
    for x, words in ((0.75, "A"), (2.2, "B")):
        c.text(words, x, -0.82, 0.14)
        _dial(c, x, -1.65, 0.55)
        scale = gauges.Scale((0, 4), (200, 440))
        _ticks(c, x, -1.65, 0.53, scale, _between(0, 4, 0.5), 0.09, 0.024)
        _labels(c, x, -1.65, 0.32, scale, {n: str(n) for n in range(5)}, 0.10)
        c.line([(x, -1.65), c.at_angle(x, -1.65, 0.42, scale.angle_deg(3.0))], 0.06, WHITE)
        c.disc(x, -1.65, 0.08, (0.05, 0.05, 0.05))
    c.rect(-0.63, -6.05, 3.55, 3.45, (0.02, 0.02, 0.02), 0.05)
    for row, names in enumerate(CAUTIONS):
        for column, words in enumerate(names):
            x = CAUTION_ORIGIN[0] + column * CAUTION_STEP[0]
            y = CAUTION_ORIGIN[1] - row * CAUTION_STEP[1]
            c.rect(x, y, 1.05, 0.46, (0.050, 0.051, 0.053), 0.03)
            split = words.split()
            size = 0.095
            if len(split) == 1:
                c.text(words, x, y, size, (0.27, 0.27, 0.25))
            else:
                half = (len(split) + 1) // 2
                c.text(" ".join(split[:half]), x, y + 0.08, size, (0.27, 0.27, 0.25))
                c.text(" ".join(split[half:]), x, y - 0.08, size, (0.27, 0.27, 0.25))
    c.text("CAUTION", -0.63, -4.15, 0.14)
    small = (
        (2.25, -4.1, 0.75, "OXYGEN", "LITERS", (0, 5), (235, 485), 1, 4.0),
        (2.25, -6.2, 0.75, "EPU FUEL", "PERCENT", (0, 100), (215, 505), 20, 100.0),
        (*CABIN, 0.80, "CABIN ALT", "FT X 1000", (0, 50), (0, 330), 10, None),
    )
    for x, y, radius, title, unit, values, angles, step, shown in small:
        scale = gauges.Scale(values, angles)
        _dial(c, x, y, radius)
        _ticks(c, x, y, radius - 0.03, scale, _between(*values, step / 5), 0.07, 0.020)
        _ticks(c, x, y, radius - 0.03, scale, _between(*values, step), 0.13, 0.032)
        names = {n: str(n) for n in range(values[0], values[1] + 1, step)}
        _labels(c, x, y, radius - 0.27, scale, names, 0.12)
        c.text(title, x, y - radius * 0.52, 0.085)
        c.text(unit, x, y - radius * 0.68, 0.06)
        if shown is not None:
            tip = c.at_angle(x, y, radius * 0.72, scale.angle_deg(shown))
            c.line([(x, y), tip], 0.07, WHITE)
            c.disc(x, y, 0.09, (0.05, 0.05, 0.05))
    u, v = CLOCK
    _dial(c, u, v, 1.0)
    for minute in range(60):
        length = 0.15 if minute % 5 == 0 else 0.07
        c.line([c.at_angle(u, v, 0.97, minute * 6), c.at_angle(u, v, 0.97 - length, minute * 6)],
               0.03 if minute % 5 == 0 else 0.018, WHITE)  # fmt: skip
    for hour in range(1, 13):
        c.text(str(hour), *c.at_angle(u, v, 0.67, hour * 30), 0.15)
    c.text("PILOT FAULT", -1.4, -8.55, 0.14)
    c.rect(-1.4, -9.4, 2.9, 1.2, (0.012, 0.03, 0.02), 0.06)
    c.text("CABIN PRESS", -1.4, -10.9, 0.13)
    for x in (-3.35, 3.35):
        for y in (-0.25, -7.0, -13.3):
            c.screw(x, y)
    return c


# --- side consoles ---

# One entry per panel, front to back: title, length in inches, then its controls:
# (kind, across, along, label, label above, label below). `across` and `along` are inches
# from the panel's middle and its front edge. Which panels there are, and their labels, follow
# published descriptions and photographs; exact places are estimated.
LEFT_CONSOLE = (
    ("TEST", 3.4, (
        ("toggle", -2.2, 1.9, "EPU/GEN", "", "OFF"), ("button", -0.8, 1.8, "MAL-IND LTS", "", ""),
        ("button", 0.8, 1.8, "FIRE-OHEAT", "", ""), ("toggle", 2.2, 1.9, "PROBE HEAT", "", "OFF"),
    )),
    ("FLT CONTROL", 4.2, (
        ("toggle", -2.2, 1.5, "SERVO ELEC", "RESET", ""),
        ("toggle", -0.7, 1.5, "LE FLAPS", "AUTO", "LOCK"),
        ("toggle", 0.8, 1.5, "ALT FLAPS", "EXTEND", "NORM"),
        ("toggle", 2.3, 1.5, "BIT", "BIT", "OFF"),
        ("lamp", -1.5, 3.3, "P", "", ""), ("lamp", 0.0, 3.3, "R", "", ""),
        ("lamp", 1.5, 3.3, "Y", "", ""),
    )),
    ("MANUAL TRIM", 3.6, (
        ("knob", -2.0, 1.9, "ROLL", "L WD", "R WD"),
        ("knob", 0.0, 1.9, "PITCH", "NOSE DN", "NOSE UP"),
        ("knob", 2.0, 1.9, "YAW", "L", "R"),
    )),
    ("FUEL", 3.4, (
        ("guard", -1.9, 1.8, "MASTER", "", "OFF"),
        ("toggle", -0.3, 1.8, "TANK INERTING", "", "OFF"),
        ("selector", 1.7, 1.8, "ENG FEED", "NORM", "FWD"),
    )),
    ("ELEC", 3.0, (
        ("toggle", -1.8, 1.6, "MAIN PWR", "", "OFF"), ("lamp", 0.0, 1.5, "FLCS PMG", "", ""),
        ("lamp", 1.0, 1.5, "MAIN GEN", "", ""), ("lamp", 2.0, 1.5, "EPU GEN", "", ""),
    )),
    ("EXT LIGHTING", 3.8, (
        ("toggle", -2.2, 1.7, "ANTI-COLL", "", "OFF"),
        ("toggle", -0.9, 1.7, "POSITION", "FLASH", "STEADY"),
        ("knob", 0.7, 1.9, "FORM", "", ""), ("selector", 2.2, 1.9, "MASTER", "NORM", "OFF"),
    )),
    ("ENG AND JET START", 3.4, (
        ("toggle", -1.8, 1.7, "JFS", "START 1", "START 2"),
        ("toggle", 0.0, 1.7, "EEC BUC", "EEC", "BUC"),
        ("toggle", 1.8, 1.7, "MAX POWER", "", "OFF"),
    )),
    ("UHF RADIO", 5.2, (
        ("knob", -2.2, 1.6, "PRESET", "", ""), ("window", 0.6, 1.4, "FREQ", "", ""),
        ("knob", -2.0, 3.9, "VOL", "", ""), ("selector", -0.2, 3.9, "MODE", "MAIN", "BOTH"),
        ("toggle", 1.8, 3.9, "SQUELCH", "ON", "OFF"),
    )),
)  # fmt: skip
RIGHT_CONSOLE = (
    ("SENSOR PWR", 3.0, (
        ("toggle", -2.0, 1.6, "FCR", "", "OFF"), ("toggle", -0.6, 1.6, "FCC", "", "OFF"),
        ("toggle", 0.8, 1.6, "SMS", "", "OFF"), ("toggle", 2.2, 1.6, "EO", "", "OFF"),
    )),
    ("INTERIOR LIGHTING", 5.4, (
        ("knob", -2.0, 1.7, "PRIMARY CONSOLES", "OFF", "BRT"),
        ("knob", -2.0, 3.9, "INST PNL", "OFF", "BRT"),
        ("knob", 0.2, 1.7, "FLOOD CONSOLES", "OFF", "BRT"),
        ("bigknob", 0.2, 3.9, "INST PNL", "OFF", "BRT"),
        ("toggle", 2.2, 1.7, "MAL-IND LTS", "BRT", "DIM"),
        ("toggle", 2.2, 3.9, "AOA INDEXER", "BRT", "DIM"),
    )),
    ("AIR COND", 3.6, (
        ("selector", -1.6, 1.9, "TEMP", "AUTO", "MAN"),
        ("selector", 1.4, 1.9, "AIR SOURCE", "NORM", "RAM"),
    )),
    ("SECURE VOICE", 3.6, (
        ("knob", -2.0, 1.9, "FILL", "", ""), ("button", 0.0, 1.9, "INIT", "", ""),
        ("knob", 2.0, 1.9, "MODE", "", ""),
    )),
    ("ANTI ICE", 2.6, (
        ("toggle", -1.5, 1.5, "ENGINE", "ON", "OFF"),
        ("toggle", 1.2, 1.5, "ANT SEL", "UPPER", "LOWER"),
    )),
    ("OXYGEN REGULATOR", 6.0, (
        ("window", -1.4, 1.6, "FLOW", "", ""), ("dial", 1.6, 1.8, "PSI", "", ""),
        ("guard", -2.0, 4.6, "EMERGENCY", "", "NORMAL"),
        ("guard", 0.0, 4.6, "DILUTER", "100 PCT", "NORMAL"),
        ("guard", 2.0, 4.6, "SUPPLY", "ON", "OFF"),
    )),
)  # fmt: skip
CONSOLE_WIDTH = 6.4


def console(panels) -> Canvas:
    """All panels of one side console. y runs from 0 at the front to minus its length."""
    length = sum(panel[1] for panel in panels)
    c = Canvas(-CONSOLE_WIDTH / 2, 0, CONSOLE_WIDTH, length, 56, PANEL_BLACK)
    front = 0.0
    for title, size, controls in panels:
        c.rect(0, front - size / 2, CONSOLE_WIDTH, size, (0.015, 0.015, 0.016))
        c.rect(0, front - size / 2, CONSOLE_WIDTH - 0.06, size - 0.06, PANEL_BLACK, 0.06)
        for x in (-3.0, 3.0):
            c.screw(x, front - 0.22, 0.08)
            c.screw(x, front - size + 0.22, 0.08)
        c.text(title, 0, front - 0.22, 0.17)
        half = len(title) * 0.17 * 0.4 + 0.15
        for side in (-1, 1):
            c.line([(side * half, front - 0.22), (side * 2.7, front - 0.22)], 0.02, WHITE)
        for kind, x, along, label, above, below in controls:
            y = front - along
            gap = {"bigknob": 0.72, "knob": 0.55, "selector": 0.60}.get(kind, 0.42)
            c.text(label, x, y + gap + 0.22 * bool(above), 0.115)
            if above:
                c.text(above, x, y + gap, 0.10)
            if below:
                c.text(below, x, y - gap, 0.10)
            if kind == "window":
                c.rect(x, y - 0.1, 1.9, 0.55, (0.12, 0.12, 0.125), 0.05)
                c.rect(x, y - 0.1, 1.75, 0.42, WINDOW, 0.03)
            elif kind == "dial":
                _dial(c, x, y, 0.62)
                scale = gauges.Scale((0, 500), (215, 505))
                _ticks(c, x, y, 0.6, scale, _between(0, 500, 50), 0.10, 0.026)
                c.line([(x, y), c.at_angle(x, y, 0.42, scale.angle_deg(300))], 0.05, WHITE)
        front -= size
    return c


def lamp_label(words: tuple[str, ...], width: float, height: float, colour, ink) -> Canvas:
    """The face of a warning light."""
    c = Canvas(-width / 2, height / 2, width, height, 90, colour)
    size = min(0.15, 1.05 * width / max(len(w) for w in words))
    for i, word in enumerate(words):
        c.text(word, 0, ((len(words) - 1) / 2 - i) * size * 1.45, size, ink, weight=0.18)
    return c


def half_disc(radius: float, start_deg: float, end_deg: float, steps: int = 16):
    """Corner points of a slice of a disc, clockwise from the top."""
    turns = [radians(start_deg + (end_deg - start_deg) * i / steps) for i in range(steps + 1)]
    return [(radius * sin(t), radius * cos(t)) for t in turns]
