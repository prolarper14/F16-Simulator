"""What each F-16A instrument should show. Plain numbers only: no graphics here.

Dial angles are degrees clockwise from the top. They were read from public photographs
(see F16_COCKPIT.md), so they are good to a few degrees. The painted marks use the same
scales as the pointers, so a pointer always agrees with its own dial.
"""

from bisect import bisect_right
from dataclasses import dataclass
from math import atan2, degrees

from f22sim.contracts import SimSnapshot


@dataclass(frozen=True, slots=True)
class Scale:
    """Joins values to dial angles with straight lines, and stops at both ends."""

    values: tuple[float, ...]
    angles_deg: tuple[float, ...]

    def angle_deg(self, value: float) -> float:
        values, angles = self.values, self.angles_deg
        if value <= values[0]:
            return angles[0]
        if value >= values[-1]:
            return angles[-1]
        i = bisect_right(values, value) - 1
        part = (value - values[i]) / (values[i + 1] - values[i])
        return angles[i] + (angles[i + 1] - angles[i]) * part


# All scaled from photographs, except where noted.
AIRSPEED_KNOTS = Scale(
    (0, 100, 150, 200, 300, 400, 500, 600, 700, 800, 850),
    (4, 32, 81, 130, 192, 237, 267, 293, 315, 336, 346),
)
# How far each Mach number sits round the inner disc. Tuned: spread over almost the whole
# disc, so the numbers stay apart. The disc shows nothing below 0.3 and stops at 2.2.
MACH = Scale((0.0, 0.3, 1.0, 2.2), (-30, -13, 78, 318))
CLIMB_1000_FPM = Scale(
    (-6, -4, -2, -1, -0.5, 0, 0.5, 1, 2, 4, 6), (90, 140, 190, 225, 247, 270, 293, 315, 350, 400,
    450)
)  # fmt: skip
RPM_PERCENT = Scale((0, 60, 100), (0, 117, 321))
NOZZLE_PERCENT = Scale((0, 100), (57, 303))
FTIT_100C = Scale((2, 7, 10, 12), (103, 213, 383, 425))
OIL_PSI = Scale((0, 100), (115, 421))
FUEL_FLOW_1000_PPH = Scale((0, 80), (58, 294))
FUEL_100_LB = Scale((0, 42), (293, 549))

LB_PER_KG = 1 / 0.45359237  # exact by definition
FEET_PER_METRE = 1 / 0.3048  # exact by definition


# --- engine: the simulator knows only the power, 0 idle, 1 full dry, 2 full afterburner ---
# Estimated from the general behaviour of this class of engine, not from engine data.


def rpm_percent(power: float) -> float:
    return 68.0 + 24.0 * min(max(power, 0.0), 1.0)


def ftit_100c(power: float) -> float:
    """Fan turbine inlet temperature, in hundreds of degrees Celsius."""
    return 4.5 + 4.8 * min(max(power, 0.0), 1.0)


def nozzle_percent(power: float) -> float:
    """Open at idle, nearly shut at full dry power, wide open with afterburner."""
    if power <= 1.0:
        return 30.0 - 25.0 * max(power, 0.0)
    return 5.0 + 85.0 * min(power - 1.0, 1.0)


def oil_psi(power: float) -> float:
    return 35.0 + 20.0 * min(max(power, 0.0), 1.0)


def usual_fuel_flow_pph(power: float) -> float:
    """Pounds per hour near sea level. Used only if the flight model burns no fuel."""
    if power <= 1.0:
        return 1000.0 + 9000.0 * max(power, 0.0)
    return 10000.0 + 38000.0 * min(power - 1.0, 1.0)


class FuelFlow:
    """Finds the fuel flow by watching how quickly the fuel goes down."""

    _WINDOW_S = 0.5

    def __init__(self) -> None:
        self.pph = 0.0
        self._start: tuple[float, float] | None = None

    def update(self, snapshot: SimSnapshot) -> float:
        now, fuel = snapshot.time_s, snapshot.state.fuel_kg
        power = max(snapshot.state.engine_power)
        if self._start is None or now < self._start[0] or fuel > self._start[1]:
            self._start = (now, fuel)  # first frame, or the flight was restarted
            self.pph = usual_fuel_flow_pph(power)
        elif now - self._start[0] >= self._WINDOW_S:
            burned = (self._start[1] - fuel) * LB_PER_KG * 3600 / (now - self._start[0])
            self.pph = burned if burned > 0 else usual_fuel_flow_pph(power) * (fuel > 0)
            self._start = (now, fuel)
        return self.pph


# The approach light beside the HUD. Real F-16s approach at roughly 11 to 13 degrees;
# the exact switching angles are estimated.
ON_SPEED_DEG = (11.0, 15.0)


def approach_light(alpha_deg: float) -> str:
    """ "slow" is the red upper arrow, "fast" the yellow lower one."""
    if alpha_deg > ON_SPEED_DEG[1]:
        return "slow"
    return "fast" if alpha_deg < ON_SPEED_DEG[0] else "on speed"


# Both estimated: how far the turn needle and the slip ball can move, in inches, and what
# moves them all the way.
TURN_NEEDLE_INCHES, _FULL_TURN_DEGPS = 0.30, 6.0
SLIP_BALL_INCHES, _FULL_SLIP_DEG = 0.27, 12.0


def _part_of_full(value: float, full: float) -> float:
    return max(-1.0, min(1.0, value / full))


def turn_needle_inches(yaw_rate_radps: float) -> float:
    """To the right in a turn to the right."""
    return TURN_NEEDLE_INCHES * _part_of_full(degrees(yaw_rate_radps), _FULL_TURN_DEGPS)


def slip_ball_inches(accelerometer_body_g) -> float:
    """The ball rolls away from the push of the tube: to the low wing in level flight."""
    _, right, down = accelerometer_body_g
    # With no weight on it, or upside down, the ball has no resting place: keep it calm.
    slip_deg = degrees(atan2(-right, max(-down, 0.2)))
    return SLIP_BALL_INCHES * _part_of_full(slip_deg, _FULL_SLIP_DEG)


def altimeter_feet(feet: float) -> float:
    """What the altimeter's wheels and pointer show together, from 0 to 100 000 feet.

    Below zero the wheels turn back past 0, like a car's distance counter: -400 feet shows
    99 600. A photograph of a parked F-16 shows exactly that reading.
    """
    return feet % 100000.0


def drum_positions(value: float, step: float, count: int) -> list[float]:
    """Where to turn each number wheel, most important digit first. 3.5 is halfway 3 and 4.

    Like a car's distance counter: only the last wheel turns steadily, and a wheel
    moves on while the one after it goes from 9 to 0. `step` is one unit of the last wheel.
    """
    units = max(value, 0.0) / step
    positions = []
    for place in range(count - 1, -1, -1):
        size = 10**place
        digit = units // size % 10
        rest = units % size
        moving = max(rest - (size - 1), 0.0) if place else units % 1.0
        positions.append(digit + moving)
    return positions
