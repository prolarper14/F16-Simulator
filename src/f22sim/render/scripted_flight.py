"""A pre-planned flight, for watching the graphics without physics.

This is a moving picture, not a simulation: speed is constant and the control
surfaces are moved to look right for each manoeuvre.
"""

from dataclasses import dataclass
from math import cos, pi, radians, sin, tan

from f22sim.contracts import AircraftState, ControlOutputs, SimSnapshot, Vector3
from f22sim.contracts.rotations import body_to_world, quaternion_from_euler
from f22sim.contracts.units import STANDARD_GRAVITY_MPS2
from f22sim.render.cameras import rotation_between, turned

SPEED_MPS = 220.0
_START_ALTITUDE_M = 130.0
_STEP_S = 1 / 120
_SPEED_OF_SOUND_MPS = 330.0  # rough value, only for the Mach display


@dataclass(frozen=True, slots=True)
class Leg:
    """Move smoothly to this roll and pitch, taking this long."""

    name: str
    duration_s: float
    roll_deg: float = 0.0
    pitch_deg: float = 0.0
    engine_power: float = 0.7  # 0 to 1 dry, up to 2 with afterburner


# Pitch 360 is level again, after a loop. Each climb is matched by an equal dive, so
# the flight ends at the height where it began and can be repeated.
SCRIPT = [
    Leg("low pass", 9.0),
    Leg("pull up", 3.0, pitch_deg=28, engine_power=2.0),
    Leg("climb", 24.0, pitch_deg=28, engine_power=2.0),
    Leg("level off", 3.0),
    Leg("level flight", 4.0),
    Leg("roll into a right turn", 2.0, roll_deg=65, engine_power=1.0),
    Leg("banked turn", 10.0, roll_deg=65, engine_power=1.0),
    Leg("change to a left turn", 3.0, roll_deg=-50),
    Leg("left turn", 6.0, roll_deg=-50),
    Leg("roll out", 2.0),
    Leg("level flight", 2.0),
    Leg("roll", 3.5, roll_deg=360),
    Leg("level flight", 2.0, roll_deg=360, engine_power=1.0),
    Leg("loop", 20.0, roll_deg=360, pitch_deg=360, engine_power=2.0),
    Leg("level flight", 3.0, roll_deg=360, pitch_deg=360),
    Leg("push over", 3.0, roll_deg=360, pitch_deg=332, engine_power=0.2),
    Leg("dive", 24.0, roll_deg=360, pitch_deg=332, engine_power=0.2),
    Leg("pull out", 3.0, roll_deg=360, pitch_deg=360),
]


class ScriptedFlight:
    def __init__(self, start_position_ned_m: Vector3 = (0.0, 0.0, -_START_ALTITUDE_M)) -> None:
        self.time_s = 0.0
        self._start_height = start_position_ned_m[2]
        self._position = start_position_ned_m
        self._heading_rad = 0.0
        self._leg = 0
        self._leg_time_s = 0.0
        self._step = 0
        self._left_over_s = 0.0
        self._power = SCRIPT[0].engine_power
        self._attitude = quaternion_from_euler(0.0, 0.0, 0.0)
        self._rates: Vector3 = (0.0, 0.0, 0.0)

    @property
    def leg_name(self) -> str:
        return SCRIPT[self._leg].name

    def advance(self, dt_s: float) -> SimSnapshot:
        """Move on by dt_s and return what to draw.

        Small fixed steps give the same path at any frame rate. The last bit of time
        that does not fill a step is added to the picture only.
        """
        self._left_over_s += dt_s
        while self._left_over_s >= _STEP_S:
            self._left_over_s -= _STEP_S
            self._one_step()
        return self._snapshot(self._left_over_s)

    def _one_step(self) -> None:
        self._step += 1
        self.time_s = self._step * _STEP_S
        self._leg_time_s += _STEP_S
        leg = SCRIPT[self._leg]
        roll, pitch = self._angles()
        # In a balanced level turn, bank angle and speed decide how fast the heading changes.
        if abs(cos(roll)) > 0.3 and abs(sin(pitch)) < 0.01 and leg.name != "roll":
            turn_rate = STANDARD_GRAVITY_MPS2 * tan(roll) / SPEED_MPS
            self._heading_rad = (self._heading_rad + turn_rate * _STEP_S) % (2 * pi)
        attitude = quaternion_from_euler(roll, pitch, self._heading_rad)
        turn = rotation_between(self._attitude, attitude)
        self._rates = tuple(angle / _STEP_S for angle in turn)
        self._attitude = attitude
        self._position = self._moved(_STEP_S)
        self._power += (leg.engine_power - self._power) * _STEP_S / 0.6
        if self._leg_time_s >= leg.duration_s - _STEP_S / 2:
            self._leg_time_s = 0.0
            self._leg = (self._leg + 1) % len(SCRIPT)
            if self._leg == 0:  # remove the tiny rounding error collected on the way
                self._position = (*self._position[:2], self._start_height)

    def _angles(self) -> tuple[float, float]:
        """Roll and pitch now. Each leg starts and ends gently."""
        leg, before = SCRIPT[self._leg], SCRIPT[self._leg - 1]
        part = min(self._leg_time_s / leg.duration_s, 1.0)
        part = part * part * part * (part * (6 * part - 15) + 10)
        # After the last leg, 360 degrees counts as 0 again.
        old_roll, old_pitch = (0.0, 0.0) if self._leg == 0 else (before.roll_deg, before.pitch_deg)
        roll = old_roll + (leg.roll_deg - old_roll) * part
        pitch = old_pitch + (leg.pitch_deg - old_pitch) * part
        return radians(roll), radians(pitch)

    def _moved(self, dt_s: float) -> Vector3:
        velocity = body_to_world(self._attitude, (SPEED_MPS, 0.0, 0.0))
        return tuple(p + v * dt_s for p, v in zip(self._position, velocity, strict=True))

    def _snapshot(self, extra_s: float) -> SimSnapshot:
        position = self._moved(extra_s)
        p, q, r = self._rates
        attitude = turned(self._attitude, (p * extra_s, q * extra_s, r * extra_s))
        controls = ControlOutputs(
            tail_symmetric_rad=_limit(0.9 * q, 0.40),
            tail_differential_rad=_limit(0.12 * p, 0.17),
            aileron_rad=_limit(0.30 * p, 0.40),
            flaperon_rad=_limit(0.8 * abs(q), 0.35),
            rudder_rad=_limit(1.5 * r, 0.40),
            nozzle_pitch_rad=_limit(1.0 * q, 0.35),
            throttle=(min(self._power, 1.0),) * 2,
            afterburner=self._power > 1.0,
        )
        state = AircraftState(
            position_ned_m=position,
            velocity_body_mps=(SPEED_MPS, 0.0, 0.0),
            attitude=attitude,
            rates_body_radps=self._rates,
            fuel_kg=2000.0,
            engine_power=(self._power, self._power),
            controls=controls,
        )
        up = -body_to_world(attitude, (0.0, 0.0, 1.0))[2]
        return SimSnapshot(
            time_s=self.time_s + extra_s,
            step=self._step,
            state=state,
            airspeed_mps=SPEED_MPS,
            mach=SPEED_MPS / _SPEED_OF_SOUND_MPS,
            dynamic_pressure_pa=0.5 * 1.0 * SPEED_MPS**2,
            alpha_rad=0.0,
            beta_rad=0.0,
            load_factor_g=-up + SPEED_MPS * q / STANDARD_GRAVITY_MPS2,
            altitude_m=-position[2],
            climb_rate_mps=-body_to_world(attitude, (SPEED_MPS, 0.0, 0.0))[2],
            height_above_ground_m=-position[2],
        )


def _limit(value: float, most: float) -> float:
    return max(-most, min(most, value))
