"""Uses small fakes, so these tests do not depend on how other modules work."""

from dataclasses import replace

import pytest

from f22sim.app.simulation import Simulation
from f22sim.contracts import (
    ControlOutputs,
    KeyState,
    PilotCommand,
    SimSettings,
    SimSnapshot,
    SimulationSettings,
    StartSettings,
)

NO_KEYS = KeyState()
PAUSE = KeyState(pressed=frozenset({"pause"}))
RESET = KeyState(pressed=frozenset({"reset"}))
SPEED_MPS = 200.0
TRIM_THROTTLE = 0.4


class FakeInput:
    def __init__(self):
        self.throttle = None
        self.dts = []

    def update(self, keys, now_s, dt_s):
        self.dts.append(dt_s)
        return PilotCommand(throttle=self.throttle)

    def reset(self, throttle):
        self.throttle = throttle

    def close(self):
        pass


class FakeController:
    def __init__(self):
        self.resets = 0

    def update(self, command, snapshot, dt_s):
        return ControlOutputs(throttle=(command.throttle, command.throttle))

    def reset(self):
        self.resets += 1


class FakeModel:
    """Moves north at a constant speed and remembers each step."""

    def __init__(self):
        self.snapshots = []

    def trim(self, wanted):
        return replace(wanted, controls=ControlOutputs(throttle=(TRIM_THROTTLE, TRIM_THROTTLE)))

    def reset(self, initial):
        self.now = SimSnapshot(0.0, 0, initial, SPEED_MPS, 0.6, 1.0, 0.0, 0.0, 1.0, 3000, 0, 3000)
        return self.now

    def step(self, controls, dt_s):
        north, east, down = self.now.state.position_ned_m
        position = (north + SPEED_MPS * dt_s, east, down)
        self.now = replace(
            self.now,
            time_s=self.now.time_s + dt_s,
            step=self.now.step + 1,
            state=replace(self.now.state, position_ned_m=position, controls=controls),
        )
        self.snapshots.append(self.now)
        return self.now


class Rig:
    def __init__(self):
        self.input, self.controller, self.model = FakeInput(), FakeController(), FakeModel()
        settings = SimSettings(
            SimulationSettings(aircraft="fake", step_hz=120, max_frame_time_s=0.25),
            StartSettings(altitude_m=3000.0, airspeed_mps=SPEED_MPS, heading_rad=0.0, fuel_kg=1.0),
        )
        self.simulation = Simulation(settings, self.input, self.controller, self.model)

    def fly(self, seconds, frames_per_second, keys=NO_KEYS):
        for _ in range(round(seconds * frames_per_second)):
            frame = self.simulation.advance(keys, 0.0, 1 / frames_per_second)
        return frame


@pytest.fixture
def rig():
    return Rig()


def test_physics_steps_are_identical_at_30_and_60_frames_per_second():
    slow, fast = Rig(), Rig()
    slow.fly(5, 30)
    fast.fly(5, 60)
    assert len(slow.model.snapshots) == 600
    assert slow.model.snapshots == fast.model.snapshots


def test_drawn_motion_is_smooth_between_physics_steps(rig):
    frames = [rig.simulation.advance(NO_KEYS, 0.0, 1 / 500) for _ in range(100)]
    positions = [frame.snapshot.state.position_ned_m[0] for frame in frames[10:]]
    moves = [b - a for a, b in zip(positions, positions[1:], strict=False)]
    assert moves == pytest.approx([SPEED_MPS / 500] * len(moves), rel=1e-6)


def test_the_flight_starts_trimmed(rig):
    frame = rig.fly(1, 60)
    assert frame.command.throttle == TRIM_THROTTLE
    assert frame.snapshot.state.controls.throttle == (TRIM_THROTTLE, TRIM_THROTTLE)


def test_pause_stops_time_and_resumes(rig):
    before = rig.fly(1, 60).snapshot
    assert rig.simulation.advance(PAUSE, 0.0, 1 / 60).paused
    assert rig.fly(1, 60).snapshot == before
    assert set(rig.input.dts[-60:]) == {0.0}  # so the throttle cannot move
    assert not rig.simulation.advance(PAUSE, 0.0, 1 / 60).paused
    assert rig.fly(1, 60).snapshot.time_s > before.time_s


def test_reset_restores_everything(rig):
    rig.simulation.advance(NO_KEYS, 0.0, 0.012)  # leaves part of a step in the clock
    rig.input.throttle = 1.0
    resets = rig.controller.resets
    frame = rig.simulation.advance(RESET, 0.0, 0.005)  # 0.0037 + 0.005 s would be a full step
    assert frame.snapshot.step == 0
    assert frame.snapshot.state.position_ned_m == (0.0, 0.0, -3000.0)
    assert frame.command.throttle == TRIM_THROTTLE
    assert rig.controller.resets == resets + 1
