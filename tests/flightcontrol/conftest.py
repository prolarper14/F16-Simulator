from math import cos, degrees, pi

import pytest

from f22sim.contracts import AircraftState, ControlOutputs, SimSnapshot
from f22sim.contracts.rotations import quaternion_from_euler


@pytest.fixture
def sensed():
    """Builds the snapshot of an aircraft in steady level flight, with chosen changes."""

    def build(
        alpha_deg=2.0,
        rates_degps=(0.0, 0.0, 0.0),
        normal_g=None,
        side_g=0.0,
        pressure_kpa=15.0,
        mach=0.6,
        controls=None,
        airspeed_mps=200.0,
    ):
        alpha_rad = alpha_deg * pi / 180.0
        normal_g = cos(alpha_rad) if normal_g is None else normal_g
        return SimSnapshot(
            time_s=0.0,
            step=0,
            state=AircraftState(
                position_ned_m=(0.0, 0.0, -3000.0),
                velocity_body_mps=(airspeed_mps, 0.0, 0.0),
                attitude=quaternion_from_euler(0.0, alpha_rad, 0.0),
                rates_body_radps=tuple(rate * pi / 180.0 for rate in rates_degps),
                controls=controls or ControlOutputs(),
            ),
            airspeed_mps=airspeed_mps,
            mach=mach,
            dynamic_pressure_pa=pressure_kpa * 1000.0,
            alpha_rad=alpha_rad,
            beta_rad=0.0,
            load_factor_g=normal_g,
            altitude_m=3000.0,
            climb_rate_mps=0.0,
            height_above_ground_m=3000.0,
            accelerometer_body_g=(0.0, side_g, -normal_g),
        )

    return build


@pytest.fixture
def surfaces():
    """The surface requests in degrees: (tail, aileron, rudder, differential tail, flap)."""

    def read(outputs):
        return tuple(
            degrees(angle)
            for angle in (
                outputs.tail_symmetric_rad,
                outputs.aileron_rad,
                outputs.rudder_rad,
                outputs.tail_differential_rad,
                outputs.leading_edge_flap_rad,
            )
        )

    return read
