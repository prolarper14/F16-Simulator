from dataclasses import fields, replace

import pytest

from f22sim.contracts import (
    AircraftState,
    ControlOutputs,
    FlightWarning,
    SimSnapshot,
    blend_snapshots,
)
from f22sim.contracts.rotations import euler_from_quaternion, quaternion_from_euler


def snapshot(value: float) -> SimSnapshot:
    """Every number is `value`, so any field that is not blended stands out."""
    vector = (value, value, value)
    numbers = {f.name: value for f in fields(ControlOutputs) if f.type is float}
    controls = ControlOutputs(**numbers, throttle=(value, value))
    state = AircraftState(
        vector, vector, (1.0, 0.0, 0.0, 0.0), vector, value, (value, value), controls
    )
    numbers = {f.name: value for f in fields(SimSnapshot) if f.type is float}
    return SimSnapshot(step=int(value), state=state, accelerometer_body_g=vector, **numbers)


@pytest.mark.parametrize("fraction", [0.0, 0.25, 1.0])
def test_every_number_is_blended(fraction):
    blended = blend_snapshots(snapshot(0.0), snapshot(1.0), fraction)
    assert blended == replace(snapshot(fraction), step=1)


def test_values_without_a_half_way_come_from_the_newer_snapshot():
    newer = replace(snapshot(1.0), crashed=True, warnings=frozenset({FlightWarning.STALL}))
    blended = blend_snapshots(snapshot(0.0), newer, 0.1)
    assert blended.crashed
    assert blended.warnings == {FlightWarning.STALL}


def test_attitude_is_blended():
    def rolled(roll_rad):
        base = snapshot(0.0)
        attitude = quaternion_from_euler(roll_rad, 0.0, 0.0)
        return replace(base, state=replace(base.state, attitude=attitude))

    blended = blend_snapshots(rolled(0.0), rolled(0.2), 0.5)
    assert euler_from_quaternion(blended.state.attitude) == pytest.approx((0.1, 0.0, 0.0))
