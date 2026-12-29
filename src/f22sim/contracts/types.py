"""Data passed between modules. See docs/PROJECT_ARCHITECTURE.md, section 5.

SI units and radians. Body axes: x forward, y right, z down.
World axes: north, east, down. Times come from time.perf_counter().
"""

from dataclasses import dataclass
from enum import Enum

type Vector3 = tuple[float, float, float]
type Quaternion = tuple[float, float, float, float]  # (w, x, y, z), body to world

# Fault bits in StickSample.flags; the same numbers as the joystick firmware.
STICK_FLAG_IMU = 1
STICK_FLAG_COMPASS = 4


class InputSource(Enum):
    JOYSTICK = "joystick"
    KEYBOARD = "keyboard"


class StickStatus(Enum):
    NOT_CONNECTED = "not connected"
    CALIBRATING = "calibrating"
    OK = "ok"
    STALE = "stale"  # connected, but no recent valid message
    FAULT = "fault"


class FlightWarning(Enum):
    STALL = "stall"
    OVER_G = "over g"
    LOW_FUEL = "low fuel"
    GROUND_PROXIMITY = "ground proximity"


@dataclass(frozen=True, slots=True)
class StickSample:
    """One orientation reading from the joystick, before centring."""

    sequence: int  # 0 to 65535, then back to 0
    received_s: float
    roll_rad: float
    pitch_rad: float
    yaw_rad: float
    flags: int = 0


@dataclass(frozen=True, slots=True)
class KeyState:
    """Keyboard actions, named after the fields of KeySettings."""

    held: frozenset[str] = frozenset()
    pressed: frozenset[str] = frozenset()  # started since the last frame


@dataclass(frozen=True, slots=True)
class PilotCommand:
    """What the pilot is asking for."""

    pitch: float = 0.0  # -1 to 1, positive nose up
    roll: float = 0.0  # -1 to 1, positive right wing down
    yaw: float = 0.0  # -1 to 1, positive nose right
    throttle: float = 0.0  # 0 idle to 1 full dry thrust
    afterburner: bool = False  # effective only at full throttle
    speedbrake: bool = False  # True asks for fully open
    pitch_override: bool = False  # True while the pilot holds the manual pitch override
    source: InputSource = InputSource.KEYBOARD
    stick_status: StickStatus = StickStatus.NOT_CONNECTED


@dataclass(frozen=True, slots=True)
class ControlOutputs:
    """Control positions. Positive angles give a positive pitch, roll or yaw moment.

    Flight control sends these as requests; AircraftState holds the actual positions.
    """

    tail_symmetric_rad: float = 0.0
    tail_differential_rad: float = 0.0  # each tail moves by this, in opposite directions
    aileron_rad: float = 0.0
    flaperon_rad: float = 0.0  # the exception: both together, positive down
    rudder_rad: float = 0.0
    nozzle_pitch_rad: float = 0.0
    leading_edge_flap_rad: float = 0.0  # positive down
    speedbrake_rad: float = 0.0  # 0 closed, positive open
    throttle: tuple[float, float] = (0.0, 0.0)  # left, right; 0 to 1
    afterburner: bool = False


@dataclass(frozen=True, slots=True)
class AircraftState:
    """Everything needed to continue the simulation from this moment."""

    position_ned_m: Vector3
    velocity_body_mps: Vector3
    attitude: Quaternion
    rates_body_radps: Vector3 = (0.0, 0.0, 0.0)
    fuel_kg: float = 0.0
    engine_power: tuple[float, float] = (0.0, 0.0)  # 0 to 1 dry, up to 2 with afterburner
    controls: ControlOutputs = ControlOutputs()


@dataclass(frozen=True, slots=True)
class SimSnapshot:
    """The state plus the values worked out from it."""

    time_s: float
    step: int
    state: AircraftState
    airspeed_mps: float
    mach: float
    dynamic_pressure_pa: float
    alpha_rad: float
    beta_rad: float
    load_factor_g: float  # 1 in level flight
    altitude_m: float
    climb_rate_mps: float
    height_above_ground_m: float
    # What accelerometers at the centre of gravity read, along the body axes, in g.
    # This is (total force without gravity) / weight: (0, 0, -1) when parked level.
    accelerometer_body_g: Vector3 = (0.0, 0.0, -1.0)
    on_ground: bool = False
    crashed: bool = False
    warnings: frozenset[FlightWarning] = frozenset()


@dataclass(frozen=True, slots=True)
class HudGlass:
    """The visible part of the HUD's glass, in metres from the pilot's eye: right, forward, up.

    Forward is along the aircraft's nose axis.
    """

    lower_left: Vector3
    lower_right: Vector3
    upper_right: Vector3
    upper_left: Vector3


@dataclass(frozen=True, slots=True)
class ViewFrame:
    """Everything render and ui receive for one drawn frame."""

    snapshot: SimSnapshot
    command: PilotCommand
    keys: KeyState
    frame_dt_s: float
    paused: bool = False
