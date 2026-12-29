"""Blend two physics steps, so motion looks smooth at any frame rate."""

from dataclasses import replace

from f22sim.contracts.rotations import blend_quaternions
from f22sim.contracts.types import AircraftState, ControlOutputs, SimSnapshot

_SNAPSHOT_NUMBERS = (
    "time_s",
    "airspeed_mps",
    "mach",
    "dynamic_pressure_pa",
    "alpha_rad",
    "beta_rad",
    "load_factor_g",
    "altitude_m",
    "climb_rate_mps",
    "height_above_ground_m",
    "accelerometer_body_g",
)
_STATE_NUMBERS = (
    "position_ned_m",
    "velocity_body_mps",
    "rates_body_radps",
    "fuel_kg",
    "engine_power",
)
_CONTROL_NUMBERS = (
    "tail_symmetric_rad",
    "tail_differential_rad",
    "aileron_rad",
    "flaperon_rad",
    "rudder_rad",
    "nozzle_pitch_rad",
    "leading_edge_flap_rad",
    "speedbrake_rad",
    "throttle",
)


def blend_snapshots(older: SimSnapshot, newer: SimSnapshot, fraction: float) -> SimSnapshot:
    """Fraction 0 gives `older`, 1 gives `newer`.

    Values that cannot be half-way, such as warnings, come from `newer`.
    """
    a, b = older.state, newer.state
    controls: ControlOutputs = replace(
        b.controls, **_blend_fields(a.controls, b.controls, _CONTROL_NUMBERS, fraction)
    )
    state: AircraftState = replace(
        b,
        attitude=blend_quaternions(a.attitude, b.attitude, fraction),
        controls=controls,
        **_blend_fields(a, b, _STATE_NUMBERS, fraction),
    )
    return replace(newer, state=state, **_blend_fields(older, newer, _SNAPSHOT_NUMBERS, fraction))


def _blend_fields(a, b, names, fraction):
    return {name: _blend(getattr(a, name), getattr(b, name), fraction) for name in names}


def _blend(a, b, fraction):
    if isinstance(a, tuple):
        return tuple(_blend(i, j, fraction) for i, j in zip(a, b, strict=True))
    return a + (b - a) * fraction
