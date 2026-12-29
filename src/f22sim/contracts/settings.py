"""Settings read from config/*.toml by f22sim.config.

Limits are written in the units of the file. A field ending in `_rad` is read
from a setting ending in `_deg` and converted.
"""

from dataclasses import dataclass, field


def limited(low: float, high: float):
    """A number that must lie between low and high, inclusive."""
    return field(metadata={"low": low, "high": high})


def one_of(*choices: str):
    return field(metadata={"choices": choices})


# --- sim.toml ---


@dataclass(frozen=True, slots=True)
class SimulationSettings:
    aircraft: str
    step_hz: int = limited(60, 1000)
    max_frame_time_s: float = limited(0.05, 1.0)


@dataclass(frozen=True, slots=True)
class StartSettings:
    altitude_m: float = limited(0, 20000)
    airspeed_mps: float = limited(0, 700)
    heading_rad: float = limited(0, 360)
    fuel_kg: float = limited(0, 20000)


@dataclass(frozen=True, slots=True)
class SimSettings:
    simulation: SimulationSettings
    start: StartSettings


# --- controls.toml ---


@dataclass(frozen=True, slots=True)
class JoystickSettings:
    enabled: bool
    port: str  # "auto", or a name such as "COM3"
    use_imu_yaw: bool
    invert_pitch: bool
    invert_roll: bool
    invert_yaw: bool
    baud: int = limited(9600, 2000000)
    stale_after_s: float = limited(0.05, 5)
    dead_zone_rad: float = limited(0, 20)
    max_tilt_rad: float = limited(5, 80)
    curve: float = limited(0, 1)  # 0 straight, 1 gentlest near the centre


@dataclass(frozen=True, slots=True)
class KeyboardSettings:
    throttle_rate_per_s: float = limited(0.05, 10)
    stick_rate_per_s: float = limited(0.1, 50)


@dataclass(frozen=True, slots=True)
class KeySettings:
    """The key for each action. Field names are the action names in KeyState."""

    throttle_up: str
    throttle_down: str
    afterburner: str
    speedbrake: str
    pitch_override: str
    rudder_left: str
    rudder_right: str
    pitch_up: str
    pitch_down: str
    roll_left: str
    roll_right: str
    recentre: str
    camera: str
    look_left: str
    look_right: str
    look_down: str
    look_back: str
    pause: str
    reset: str
    quit: str


@dataclass(frozen=True, slots=True)
class ControlSettings:
    joystick: JoystickSettings
    keyboard: KeyboardSettings
    keys: KeySettings


# --- graphics.toml ---


@dataclass(frozen=True, slots=True)
class WindowSettings:
    fullscreen: bool
    vsync: bool
    show_frame_rate: bool
    width: int = limited(320, 7680)
    height: int = limited(240, 4320)


@dataclass(frozen=True, slots=True)
class ViewSettings:
    quality: str = one_of("low", "medium", "high")
    field_of_view_rad: float = limited(30, 120)
    view_distance_m: float = limited(1000, 200000)


@dataclass(frozen=True, slots=True)
class GraphicsSettings:
    window: WindowSettings
    view: ViewSettings
