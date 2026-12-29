"""Flies the controller with the real physics, through the public functions only.

The limits leave room for changes to the aircraft data. The numbers measured when this was
written are in config/flightcontrol/F16_FLIGHT_CONTROL.md.
"""

import shutil
from dataclasses import replace
from math import cos, degrees, isfinite, radians, sin, tan
from pathlib import Path

import pytest

from f22sim.contracts import AircraftState, PilotCommand
from f22sim.contracts.rotations import (
    euler_from_quaternion,
    quaternion_from_euler,
)
from f22sim.flightcontrol import create_flight_controller
from f22sim.physics import create_flight_model

CONFIG = Path(__file__).parents[2] / "config"
SPEED_OF_SOUND_MPS = {0: 340.3, 3000: 328.6, 9000: 303.8, 12000: 295.1}
AIRCRAFT = ("f16", "f16_validation")
# (altitude in m, airspeed in m/s)
# All of these can be flown level without the afterburner.
CONDITIONS = [(0, 100), (0, 200), (0, 300), (3000, 130), (3000, 250), (9000, 160), (12000, 250)]
# (altitude in m, Mach number), only reached with the afterburner: up to 105 kPa
FAST = [(0, 0.95), (0, 1.2), (3000, 1.1), (9000, 1.6), (12000, 1.8)]


class Flight:
    def __init__(
        self,
        altitude_m,
        airspeed_mps,
        aircraft="f16",
        step_hz=120,
        effectiveness=1.0,
        late_steps=0,
        change_start=lambda state: state,
    ):
        self.model = create_flight_model(CONFIG / "aircraft" / aircraft)
        self.controller = create_flight_controller(
            CONFIG / "flightcontrol" / f"{Path(aircraft).name}.toml"
        )
        self.dt_s = 1 / step_hz
        self.effectiveness = effectiveness
        start = self.model.trim(
            AircraftState(
                position_ned_m=(0.0, 0.0, -altitude_m),
                velocity_body_mps=(airspeed_mps, 0.0, 0.0),
                attitude=(1.0, 0.0, 0.0, 0.0),
                fuel_kg=2000.0,
            )
        )
        self.trimmed = start.controls
        self.now = self.model.reset(change_start(start))
        self.log = []
        self.waiting = [start.controls] * late_steps

    def fly(self, seconds, command=None):
        """`command` is a PilotCommand or a function of time. Throttle stays trimmed if 0."""
        for i in range(round(seconds / self.dt_s)):
            wanted = command(i * self.dt_s) if callable(command) else command or PilotCommand()
            if wanted.throttle == 0.0:
                wanted = replace(wanted, throttle=self.trimmed.throttle[0])
            self.waiting.append(self.controller.update(wanted, self.now, self.dt_s))
            self._step(self.waiting.pop(0))
        return self

    def _step(self, controls):
        """Stronger or weaker surfaces are imitated by exaggerating the movement from trim."""
        share, tail = self.effectiveness, self.trimmed.tail_symmetric_rad
        controls = replace(
            controls,
            tail_symmetric_rad=tail + share * (controls.tail_symmetric_rad - tail),
            tail_differential_rad=share * controls.tail_differential_rad,
            aileron_rad=share * controls.aileron_rad,
            rudder_rad=share * controls.rudder_rad,
        )
        self.now = self.model.step(controls, self.dt_s)
        self.log.append(self.now)

    def alpha_deg(self):
        return [degrees(s.alpha_rad) for s in self.log]

    def beta_deg(self):
        return [degrees(s.beta_rad) for s in self.log]

    def g(self):
        return [s.load_factor_g for s in self.log]

    def rate_degps(self, axis):
        return [degrees(s.state.rates_body_radps[axis]) for s in self.log]

    def tail_deg(self):
        return [degrees(s.state.controls.tail_symmetric_rad) for s in self.log]

    def rudder_deg(self):
        return [degrees(s.state.controls.rudder_rad) for s in self.log]

    def bank_deg(self):
        return degrees(euler_from_quaternion(self.now.state.attitude)[0])


def full(pitch=0.0, roll=0.0, yaw=0.0):
    return PilotCommand(pitch, roll, yaw, throttle=1.0, afterburner=True)


def flying_fast(altitude_m, mach, **options):
    """Put the aircraft at a speed that it cannot trim at, and let it settle there."""

    def change(state):
        speed_mps = mach * SPEED_OF_SOUND_MPS[altitude_m]
        alpha_rad = radians(1.5)
        return replace(
            state,
            velocity_body_mps=(speed_mps * cos(alpha_rad), 0.0, speed_mps * sin(alpha_rad)),
            attitude=quaternion_from_euler(0.0, alpha_rad, 0.0),
            engine_power=(2.0, 2.0),
        )

    return Flight(altitude_m, 250, change_start=change, **options).fly(8, full())


def reversals(values, smallest):
    """How often the movement changes direction, ignoring any smaller than `smallest`."""
    count, direction, extreme = 0, 0, values[0]
    for value in values:
        if (value - extreme) * direction > 0:
            extreme = value
        elif abs(value - extreme) > smallest:
            count += direction != 0
            direction, extreme = (1 if value > extreme else -1), value
    return count


def spread(values):
    return max(values) - min(values)


@pytest.mark.parametrize("aircraft", AIRCRAFT)
@pytest.mark.parametrize("altitude_m, airspeed_mps", CONDITIONS)
def test_hands_off_stays_level(aircraft, altitude_m, airspeed_mps):
    flight = Flight(altitude_m, airspeed_mps, aircraft).fly(20)
    assert flight.now.altitude_m == pytest.approx(altitude_m, abs=20)
    assert abs(flight.now.climb_rate_mps) < 5
    assert abs(flight.bank_deg()) < 2
    assert all(0.95 < g < 1.05 for g in flight.g())
    assert max(flight.alpha_deg()) < 20


@pytest.mark.parametrize("altitude_m, airspeed_mps", CONDITIONS)
def test_a_nudge_dies_away(altitude_m, airspeed_mps):
    flight = Flight(altitude_m, airspeed_mps)
    flight.fly(0.5, PilotCommand(0.3, 0.6, 0.5)).fly(8)
    last_second = flight.log[-120:]
    assert spread([s.load_factor_g for s in last_second]) < 0.1
    for axis in range(3):
        rates = [degrees(s.state.rates_body_radps[axis]) for s in last_second]
        assert spread(rates) < 1.5
        assert abs(rates[-1]) < 6


def test_hands_off_for_a_minute():
    flight = Flight(3000, 200).fly(60)
    assert flight.now.altitude_m == pytest.approx(3000, abs=20)
    assert abs(flight.bank_deg()) < 2


@pytest.mark.parametrize("altitude_m, mach", FAST)
@pytest.mark.parametrize("effectiveness, late_steps", [(1.0, 0), (0.7, 1), (1.3, 1)])
def test_no_shaking_and_no_excess_beyond_the_speed_of_sound(
    altitude_m, mach, effectiveness, late_steps
):
    """With NASA's last gain held above 56 kPa, the third case shakes from about 60 kPa."""

    def flight():
        return flying_fast(altitude_m, mach, effectiveness=effectiveness, late_steps=late_steps)

    level = flight()
    assert spread(level.tail_deg()[-120:]) < 0.2
    assert level.now.load_factor_g == pytest.approx(1, abs=0.1)
    pulled = level.fly(5, full(pitch=1.0))
    share = min(effectiveness, 1.0)  # weaker surfaces do less
    assert 6 * share < max(pulled.g()) < 9.5
    assert max(pulled.alpha_deg()) < 26
    assert reversals(pulled.tail_deg()[-120:], 0.05) <= 1  # a vibration would give many
    kicked = flight().fly(0.3, full(yaw=0.3)).fly(5, full())
    # With NASA's rudder gain, 1 everywhere, the third case keeps swinging at Mach 1.2.
    assert spread(kicked.rudder_deg()[-120:]) < 0.1
    rolled = flight().fly(2, full(roll=1.0))
    assert 110 * share < max(rolled.rate_degps(0)) < 230
    assert max(map(abs, rolled.beta_deg())) < 4
    rolled.fly(3, full())
    assert abs(rolled.rate_degps(0)[-1]) < 3
    assert reversals(rolled.rate_degps(0)[-60:], 0.05) <= 1


@pytest.mark.parametrize("altitude_m, mach", [(0, 1.2), (3000, 1.1), (12000, 1.8)])
def test_the_speed_brake_leaves_g_alone_beyond_the_speed_of_sound(altitude_m, mach):
    flight = flying_fast(altitude_m, mach)
    for brake in (True, False):
        before = len(flight.log)
        flight.fly(5, replace(full(), speedbrake=brake))
        assert all(0.9 < g < 1.1 for g in flight.g()[before:])


@pytest.mark.parametrize("altitude_m, airspeed_mps", [(3000, 130), (3000, 200), (9000, 300)])
def test_the_speed_brake_hardly_disturbs_level_flight(altitude_m, airspeed_mps):
    flight = Flight(altitude_m, airspeed_mps).fly(1)
    start_mps = flight.now.airspeed_mps
    for open_or_close in (PilotCommand(speedbrake=True), PilotCommand()):
        before = len(flight.log)
        flight.fly(4, open_or_close)
        assert all(0.95 < g < 1.05 for g in flight.g()[before:])
        assert max(map(abs, flight.rate_degps(1)[before:])) < 1
        assert abs(flight.now.climb_rate_mps) < 5
    assert flight.now.airspeed_mps < start_mps - 1  # and it does slow the aircraft down


@pytest.mark.parametrize("aircraft", AIRCRAFT)
@pytest.mark.parametrize("altitude_m, airspeed_mps", CONDITIONS)
def test_full_aft_stick_respects_the_limits(aircraft, altitude_m, airspeed_mps):
    flight = Flight(altitude_m, airspeed_mps, aircraft).fly(10, full(pitch=1.0))
    assert max(flight.alpha_deg()) < 28
    assert max(flight.g()) < 9.3
    # The limiter must limit, not spoil: fast enough means many g, slow means high alpha.
    assert max(flight.g()) > 7.0 or max(flight.alpha_deg()) > 22


@pytest.mark.parametrize("altitude_m, airspeed_mps", CONDITIONS)
def test_full_forward_stick_respects_the_negative_limit(altitude_m, airspeed_mps):
    flight = Flight(altitude_m, airspeed_mps).fly(4, full(pitch=-1.0))
    assert -3.5 < min(flight.g()) < 0


@pytest.mark.parametrize("altitude_m, airspeed_mps", CONDITIONS)
def test_roll(altitude_m, airspeed_mps):
    flight = Flight(altitude_m, airspeed_mps).fly(2, full(roll=1.0))
    fastest = max(flight.rate_degps(0))
    assert 90 < fastest < 320
    assert max(map(abs, flight.beta_deg())) < 6
    flight.fly(4, full())
    assert abs(flight.rate_degps(0)[-1]) < 8
    assert spread(flight.rate_degps(0)[-60:]) < 2


def test_ninety_degrees_of_bank_within_the_military_limit():
    """MIL-STD-1797, level 1, for fighters at medium speed: 90 degrees in 1.3 s.

    Read in table 8a of VPI-Aero-200, https://archive.aoe.vt.edu/mason/Mason_f/VPI-Aero-200.pdf
    """
    flight = Flight(3000, 250)
    turned_deg = seconds = 0.0
    while turned_deg < 90:
        flight.fly(flight.dt_s, PilotCommand(roll=1.0))
        turned_deg += flight.rate_degps(0)[-1] * flight.dt_s
        seconds += flight.dt_s
        assert seconds < 1.3


def test_small_pull_gives_the_requested_g_without_overshoot():
    flight = Flight(3000, 250).fly(6, PilotCommand(pitch=0.4))
    asked_g = 1 + 0.5 + 7.5 * (0.4 - 0.19) / 0.81  # the graph in f16.toml
    assert flight.g()[-1] == pytest.approx(asked_g, abs=0.25)
    assert max(flight.g()) < asked_g + 0.15


def test_rudder_swings_the_nose_and_returns():
    flight = Flight(3000, 200).fly(2, PilotCommand(yaw=1.0))
    assert -20 < min(flight.beta_deg()) < -3  # nose right of the wind
    flight.fly(6)
    assert abs(flight.beta_deg()[-1]) < 1


MANOEUVRES = {
    "pull and roll": lambda t: full(1, 1),
    "roll, then pull": lambda t: full(1 if t > 1 else 0, 1),
    "pull, then roll": lambda t: full(1, 1 if t > 3 else 0),
    "pitch reversals": lambda t: full(1 if int(t) % 2 == 0 else -1),
    "roll reversals": lambda t: full(0, 1 if int(t) % 2 == 0 else -1),
    "pulling roll reversals": lambda t: full(1, 1 if int(t / 2) % 2 == 0 else -1),
    "crossed controls": lambda t: full(1 if t > 1 else 0, 1, -1),
}


@pytest.mark.parametrize("name", MANOEUVRES)
@pytest.mark.parametrize("altitude_m, airspeed_mps", [(0, 300), (3000, 130), (9000, 250)])
def test_violent_flying_never_loses_control(name, altitude_m, airspeed_mps):
    flight = Flight(altitude_m, airspeed_mps).fly(8, MANOEUVRES[name])
    assert max(flight.alpha_deg()) < 29
    assert max(flight.g()) < 10
    assert max(map(abs, flight.beta_deg())) < 9
    flight.fly(4, full())
    assert abs(flight.rate_degps(0)[-1]) < 8


def test_control_returns_after_rolling_with_full_forward_stick():
    """NASA's system has no negative alpha limiter: this leaves normal flight, then recovers."""
    flight = Flight(3000, 130).fly(5, full(-1, 1)).fly(20, full())
    assert -2 < flight.alpha_deg()[-1] < 8
    assert flight.g()[-1] == pytest.approx(1, abs=0.4)


def nose_at(pitch_deg, airspeed_mps):
    def change(state):
        return replace(
            state,
            attitude=quaternion_from_euler(0.0, radians(pitch_deg), 0.0),
            velocity_body_mps=(airspeed_mps, 0.0, 0.0),
        )

    return change


@pytest.mark.parametrize(
    "pitch_deg, airspeed_mps", [(89, 30), (80, 60), (60, 0), (0, 0), (-89, 60)]
)
def test_recovers_hands_off_after_running_out_of_speed(pitch_deg, airspeed_mps):
    flight = Flight(9000, 200, change_start=nose_at(pitch_deg, airspeed_mps)).fly(40)
    for s in flight.log:
        assert all(isfinite(x) for x in (*s.state.velocity_body_mps, *s.state.rates_body_radps))
    assert -3 < flight.alpha_deg()[-1] < 12
    assert flight.g()[-1] == pytest.approx(1, abs=0.3)
    assert max(map(abs, flight.rate_degps(0)[-120:])) < 5


def tail_heavy(folder):
    """A copy of the F-16 with its centre of gravity at 37.5% of the chord, NASA's worst case."""
    copy = folder / "f16"
    shutil.copytree(CONFIG / "aircraft" / "f16", copy)
    text = (copy / "aircraft.toml").read_text("utf-8")
    line = "centre_of_gravity_chord_fraction = { value = 0.35,"
    assert text.count(line) == 1
    (copy / "aircraft.toml").write_text(text.replace(line, line.replace("0.35", "0.375")), "utf-8")
    return copy


def rock_out(flight, longest_s, reaction_s=0.3):
    """NASA's technique: pull while the nose rises, push while it falls, until it stays down."""
    late = round(reaction_s / flight.dt_s)
    for _ in range(round(longest_s / flight.dt_s)):
        if flight.alpha_deg()[-1] < 25:
            break
        rising = flight.log[-1 - late].state.rates_body_radps[1] > 0
        pitch = 1.0 if rising else -1.0
        flight.fly(flight.dt_s, PilotCommand(pitch, throttle=0.01, pitch_override=True))
    return flight.fly(10)


@pytest.mark.parametrize(
    "heavy_tail, pitch_deg, airspeed_mps, stick, longest_s",
    [
        (False, 60, 160, 1.0, 12),
        (False, 80, 130, 0.0, 12),
        (False, 89, 80, 0.0, 12),
        (True, 60, 160, 1.0, 25),
        (True, 89, 80, 1.0, 25),
    ],
)
def test_the_deep_stall_and_the_way_out(
    tmp_path, heavy_tail, pitch_deg, airspeed_mps, stick, longest_s
):
    """NASA found this trap and this way out (TP-1538, pages 25 to 29, figures 44, 53 and 54).

    From about 45 to 58 degrees of alpha, full nose-down tail no longer lowers the nose. The
    computer already holds full nose-down, so nothing in the normal law could be tuned to help.
    With the centre of gravity further back (the last two), the speed brake alone fails. The
    aircraft turns left meanwhile: we measure 10 to 18 degrees per second, NASA about 16 to 20.
    Rocking took 6 to 8 s, and up to 13 s with the heavy tail. NASA's two flights took 8 and 30 s.
    """
    aircraft = tail_heavy(tmp_path) if heavy_tail else "f16"
    flight = Flight(9000, 200, aircraft, change_start=nose_at(pitch_deg, airspeed_mps))
    flight.fly(30, PilotCommand(stick, throttle=0.01)).fly(15)
    assert min(flight.alpha_deg()[-600:]) > 40  # stuck, hands off
    assert flight.tail_deg()[-1] == pytest.approx(-25)
    assert -25 < min(flight.rate_degps(2)[-600:]) and max(flight.rate_degps(2)[-600:]) < 5
    rock_out(flight, longest_s)
    assert max(map(abs, flight.alpha_deg()[-600:])) < 25


def test_holding_the_pitch_override_does_not_overload_the_aircraft():
    held = PilotCommand(1.0, 1.0, throttle=1.0, afterburner=True, pitch_override=True)
    flight = Flight(3000, 250).fly(8, held)
    assert max(flight.g()) < 9.7 and max(flight.alpha_deg()) < 29


def spinning(alpha_deg, yaw_rate_degps):
    """Falling flat at 80 m/s while turning about the direction of the fall."""

    def change(state):
        alpha_rad, r = radians(alpha_deg), radians(yaw_rate_degps)
        return replace(
            state,
            attitude=quaternion_from_euler(0.0, alpha_rad - radians(90), 0.0),
            velocity_body_mps=(80 * cos(alpha_rad), 0.0, 80 * sin(alpha_rad)),
            rates_body_radps=(r / tan(alpha_rad), 0.0, r),
        )

    return change


@pytest.mark.parametrize("alpha_deg", [43, 60])
@pytest.mark.parametrize("yaw_rate_degps", [80, -80])
def test_spins_are_stopped_hands_off(alpha_deg, yaw_rate_degps):
    """The computer must stop the spin, as NASA says it did (page 26). It took 1.4 to 4.7 s.

    What follows may be a deep stall, which turns left at up to 20 degrees per second because of
    the sideways push. So the limit of 30 is for the spin only. In these four cases the aircraft
    also left the deep stall by itself, but after 4 to 20 s. That depends on small details, so it
    is not tested: the pilot's way out is.
    """
    flight = Flight(9000, 200, change_start=spinning(alpha_deg, yaw_rate_degps))
    flight.fly(6, PilotCommand(throttle=0.01))
    before = len(flight.log)
    flight.fly(20, PilotCommand(throttle=0.01))
    assert max(map(abs, flight.rate_degps(2)[before:])) < 30


@pytest.mark.parametrize("pitch_deg", [20, 30])
@pytest.mark.parametrize("roll", [0.0, 1.0])
def test_running_out_of_speed_with_full_aft_stick_stays_out_of_the_deep_stall(pitch_deg, roll):
    """The alpha limiter must act well before 45 degrees. We measured 30.5 to 35.0.

    This is not a promise for every flight: other speeds and steeper climbs reach the deep stall.
    """
    flight = Flight(9000, 200, change_start=nose_at(pitch_deg, 130))
    flight.fly(30, PilotCommand(pitch=1.0, roll=roll, throttle=0.01))
    assert max(flight.alpha_deg()) < 36
    assert flight.now.airspeed_mps < 200


@pytest.mark.parametrize("effectiveness", [0.7, 1.3])
@pytest.mark.parametrize("late_steps", [0, 1])
@pytest.mark.parametrize("altitude_m, airspeed_mps", [(0, 300), (3000, 130), (6000, 250)])
def test_tolerates_wrong_aircraft_data_and_delay(
    effectiveness, late_steps, altitude_m, airspeed_mps
):
    def flight():
        return Flight(altitude_m, airspeed_mps, effectiveness=effectiveness, late_steps=late_steps)

    pulled = flight().fly(6, full(pitch=1.0))
    assert max(pulled.alpha_deg()) < 28 and max(pulled.g()) < 9.5
    rolled = flight().fly(2, full(roll=1.0)).fly(4, full())
    assert max(map(abs, rolled.beta_deg())) < 7
    assert spread(rolled.rate_degps(0)[-60:]) < 2


@pytest.mark.parametrize("step_hz", [60, 400])
def test_the_step_rate_does_not_change_the_flight(step_hz):
    def fly(rate):
        flight = Flight(3000, 200, step_hz=rate).fly(2, PilotCommand(0.4, 0.3))
        return (flight.alpha_deg()[-1], flight.g()[-1], flight.bank_deg())

    alpha_deg, g, bank_deg = fly(120)
    assert fly(step_hz) == (
        pytest.approx(alpha_deg, abs=0.2),
        pytest.approx(g, abs=0.1),
        pytest.approx(bank_deg, abs=1.5),
    )
