"""Flies the shipped aircraft with the shipped settings, from joystick messages to motion.

Everything from the joystick's bytes to the motion is real, except the USB port, the clock
and the reading thread, so every run gives the same result.
"""

from dataclasses import replace
from math import asin, atan2, degrees, isfinite
from pathlib import Path

import pytest
from fake_joystick import FakeJoystick

from f22sim.app.simulation import Simulation
from f22sim.config import load_control_settings, load_sim_settings
from f22sim.contracts import InputSource, KeyState, StartSettings, StickStatus
from f22sim.flightcontrol import create_flight_controller
from f22sim.input.pilot import PilotInput
from f22sim.input.receiver import LineReceiver
from f22sim.physics import create_flight_model

CONFIG = Path(__file__).parents[2] / "config"
FRAME_S = 1 / 60
AIRCRAFT = load_sim_settings(CONFIG).simulation.aircraft


@pytest.fixture(scope="module")
def model():
    return create_flight_model(CONFIG / "aircraft" / AIRCRAFT)


class Stick:
    """The fake Arduino, read without a thread. Tilt in degrees: right and back are positive."""

    def __init__(self):
        self.now_s = 0.0
        self.roll = self.pitch = 0.0
        self.arduino = FakeJoystick(
            motion=lambda _: (self.roll, self.pitch, 0.0),
            clock=lambda: self.now_s,
            sleep=lambda _: None,
        )
        self._receiver = LineReceiver()
        self._receiver.connected("fake")

    def wait(self, dt_s):
        self.now_s += dt_s
        try:
            self._receiver.feed(self.arduino.read(), self.now_s)
        except OSError as error:  # unplugged; StickReader does the same
            self._receiver.disconnected(str(error))

    @property
    def state(self):
        return self._receiver.state

    def close(self):
        pass


class Flight:
    def __init__(self, model, start=None):
        settings = load_sim_settings(CONFIG)
        if start:
            settings = replace(settings, start=start)
        controller = create_flight_controller(CONFIG / "flightcontrol" / f"{AIRCRAFT}.toml")
        self.stick = Stick()
        pilot = PilotInput(load_control_settings(CONFIG), self.stick)
        self.simulation = Simulation(settings, pilot, controller, model)
        self.frames = []
        self.fly(1.5)  # the joystick calibrates, then its first sample becomes the centre
        self.frames.clear()

    def fly(self, seconds, *held, press=(), roll=0.0, pitch=0.0):
        """Hold keys and a stick position. `press` is a tap at the start."""
        self.stick.roll, self.stick.pitch = roll, pitch
        for i in range(round(seconds / FRAME_S)):
            self.stick.wait(FRAME_S)
            keys = KeyState(frozenset(held), frozenset(press if i == 0 else ()))
            self.frames.append(self.simulation.advance(keys, self.stick.now_s, FRAME_S))
        return self

    @property
    def last(self):
        return self.frames[-1].snapshot

    def values(self, name):
        return [getattr(frame.snapshot, name) for frame in self.frames]


def bank_deg(snapshot):
    w, x, y, z = snapshot.state.attitude
    return degrees(atan2(2 * (w * x + y * z), 1 - 2 * (x * x + y * y)))


def nose_deg(snapshot):
    w, x, y, z = snapshot.state.attitude
    return degrees(asin(max(-1.0, min(1.0, 2 * (w * y - z * x)))))


def turn_rate_degps(snapshot):
    return degrees(snapshot.state.rates_body_radps[2])


# --- each control moves the aircraft the right way ---


@pytest.mark.parametrize("side", [1, -1])
def test_tilting_the_joystick_sideways_banks_the_aircraft(model, side):
    flight = Flight(model).fly(1, roll=20 * side)
    assert flight.frames[-1].command.source is InputSource.JOYSTICK
    assert 15 < side * bank_deg(flight.last) < 170


@pytest.mark.parametrize("side", [1, -1])
def test_pulling_raises_the_nose_and_pushing_lowers_it(model, side):
    flight = Flight(model)
    before = nose_deg(flight.fly(0.1).last)
    flight.fly(2, pitch=15 * side)
    assert side * (nose_deg(flight.last) - before) > 3  # the F-16 may push less than it pulls
    assert side * (flight.last.load_factor_g - 1) > 0.3


@pytest.mark.parametrize(
    ("key", "measure", "sign"),
    [
        ("roll_right", bank_deg, 1),
        ("roll_left", bank_deg, -1),
        ("pitch_up", nose_deg, 1),
        ("pitch_down", nose_deg, -1),
        ("rudder_right", turn_rate_degps, 1),
        ("rudder_left", turn_rate_degps, -1),
    ],
)
def test_the_arrow_and_rudder_keys_steer_without_a_joystick(model, key, measure, sign):
    flight = Flight(model)
    flight.stick.arduino.plugged_in = False
    flight.fly(0.5)
    before = measure(flight.last)
    flight.fly(0.5, key)
    assert flight.frames[-1].command.source is InputSource.KEYBOARD
    assert sign * (measure(flight.last) - before) > 0.5


def test_throttle_afterburner_and_speed_brake_change_the_speed(model):
    def speed_after(*held, press=()):
        flight = Flight(model).fly(2.5, *held).fly(10, press=press)
        return flight.last.airspeed_mps

    cruise = speed_after()
    dry = speed_after("throttle_up")
    assert speed_after("throttle_down") < cruise - 5
    assert speed_after(press=["speedbrake"]) < cruise - 5
    assert cruise + 5 < dry < speed_after("throttle_up", press=["afterburner"]) - 20


# --- flying ---


def test_hands_off_it_stays_level_for_a_minute(model):
    flight = Flight(model)
    start_m = flight.fly(0.1).last.altitude_m
    flight.fly(60)
    assert flight.last.altitude_m == pytest.approx(start_m, abs=20)
    assert abs(bank_deg(flight.last)) < 1
    assert all(0.9 < g < 1.1 for g in flight.values("load_factor_g"))


def test_a_banked_turn_changes_the_heading(model):
    """Bank, pull, roll out: what every pilot does first."""
    flight = Flight(model).fly(0.8, roll=22).fly(8, pitch=15).fly(0.8, roll=-22)
    north, east, _ = flight.last.state.position_ned_m
    earlier = flight.frames[-10].snapshot.state.position_ned_m
    heading = degrees(atan2(east - earlier[1], north - earlier[0]))
    assert 20 < heading < 180
    assert not flight.last.crashed


def test_wild_flying_stays_finite_and_within_the_limits(model):
    high = StartSettings(altitude_m=12000.0, airspeed_mps=240.0, heading_rad=0.0, fuel_kg=2000.0)
    flight = Flight(model, high)
    moves = [(35, 35), (-35, 35), (0, -35), (35, 0), (-35, -35), (0, 35)]
    for i in range(24):
        roll, pitch = moves[i % len(moves)]
        flight.fly(1.5, "throttle_up", roll=roll, pitch=pitch)
    assert not flight.last.crashed
    assert all(isfinite(g) for g in flight.values("load_factor_g"))
    assert max(flight.values("load_factor_g")) < 10.5
    assert max(map(degrees, flight.values("alpha_rad"))) < 32


# --- trouble ---


@pytest.mark.parametrize(
    ("trouble", "status"),
    [
        ({"plugged_in": False}, StickStatus.NOT_CONNECTED),
        ({"silent": True}, StickStatus.STALE),
    ],
)
def test_losing_the_joystick_in_a_turn_lets_go_of_the_controls(model, trouble, status):
    flight = Flight(model).fly(1, "throttle_up", roll=20, pitch=15)
    throttle = flight.frames[-1].command.throttle
    for name, value in trouble.items():
        setattr(flight.stick.arduino, name, value)
    flight.fly(1, roll=20, pitch=15)
    command = flight.frames[-1].command
    assert command.stick_status is status
    assert (command.roll, command.pitch) == (0.0, 0.0)
    assert command.throttle == throttle
    assert flight.last.load_factor_g < 2


def test_hitting_the_ground_stops_the_flight_until_reset(model):
    low = StartSettings(altitude_m=400.0, airspeed_mps=200.0, heading_rad=0.0, fuel_kg=2000.0)
    flight = Flight(model, low)
    start = flight.fly(0.1).last
    flight.fly(15, pitch=-35)
    assert flight.last.crashed
    assert 0 < flight.last.height_above_ground_m < 8  # the nose touches first
    stopped = flight.last
    assert flight.fly(1, "throttle_up", roll=20).last == stopped
    assert not flight.fly(0.1, press=["pause"]).frames[-1].paused
    flight.fly(0.1, press=["reset"])
    assert not flight.last.crashed
    assert flight.last.altitude_m == pytest.approx(start.altitude_m, abs=5)
    assert flight.fly(1).last.time_s > 1


def test_a_frozen_picture_at_the_ground_does_not_carry_the_aircraft_through_it(model):
    low = StartSettings(altitude_m=400.0, airspeed_mps=200.0, heading_rad=0.0, fuel_kg=2000.0)
    impact_s = Flight(model, low).fly(15, pitch=-35).last.time_s
    frozen = Flight(model, low)
    while frozen.fly(FRAME_S, pitch=-35).last.time_s < impact_s - 0.1:
        pass
    frame = frozen.simulation.advance(KeyState(), frozen.stick.now_s, 5.0)
    assert frame.snapshot.crashed
    assert frame.snapshot.time_s == pytest.approx(impact_s, abs=0.05)


def test_reset_restores_steady_flight_after_a_wild_ride(model):
    flight = Flight(model).fly(3, "throttle_up", roll=35, pitch=35, press=["speedbrake"])
    flight.fly(0.05, press=["reset"])
    flight.frames.clear()
    flight.fly(5)
    assert all(0.9 < g < 1.1 for g in flight.values("load_factor_g"))
    assert abs(bank_deg(flight.last)) < 1
    assert not flight.frames[-1].command.speedbrake
