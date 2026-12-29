"""The controller on its own, fed with made-up measurements. No physics here."""

from dataclasses import astuple
from math import cos, exp, inf, isfinite, nan, radians, sin
from pathlib import Path

import pytest

from f22sim.contracts import ControlOutputs, PilotCommand
from f22sim.flightcontrol import create_flight_controller
from f22sim.flightcontrol.controller import _EasedCommand, _Sensors

FOLDER = Path(__file__).parents[2] / "config" / "flightcontrol"
DT_S = 1 / 120


@pytest.fixture
def controller():
    return create_flight_controller(FOLDER / "f16.toml")


def hold(controller, snapshot, command=None, seconds=0.5, step_hz=120):
    """Repeat the same measurement, as if the aircraft did not react."""
    for _ in range(round(seconds * step_hz)):
        outputs = controller.update(command or PilotCommand(), snapshot, 1 / step_hz)
    return outputs


def test_the_first_request_leaves_the_trimmed_surfaces_alone(controller, sensed, surfaces):
    for alpha_deg, tail_deg in ((0.0, 1.0), (4.0, -2.0), (12.0, 0.5), (20.0, -3.0)):
        controller.reset()
        trimmed = ControlOutputs(tail_symmetric_rad=radians(tail_deg))
        snapshot = sensed(alpha_deg=alpha_deg, controls=trimmed)
        tail, aileron, rudder, differential, _ = surfaces(
            controller.update(PilotCommand(), snapshot, 1e-6)
        )
        assert tail == pytest.approx(tail_deg, abs=1e-3)
        assert (aileron, rudder, differential) == pytest.approx((0, 0, 0), abs=1e-9)


def test_level_flight_is_left_alone(controller, sensed, surfaces):
    trimmed = ControlOutputs(tail_symmetric_rad=radians(-2.0))
    outputs = hold(controller, sensed(alpha_deg=10.0, controls=trimmed), seconds=5)
    assert surfaces(outputs)[:4] == pytest.approx((-2.0, 0, 0, 0), abs=1e-6)


@pytest.mark.parametrize("side", [1, -1])
def test_stick_and_pedals_move_the_right_surface_the_right_way(controller, sensed, surfaces, side):
    level = sensed()
    assert side * surfaces(hold(controller, level, PilotCommand(pitch=side)))[0] > 5
    controller.reset()
    _, aileron, _, differential, _ = surfaces(hold(controller, level, PilotCommand(roll=side)))
    assert side * aileron > 5
    assert differential == pytest.approx(aileron / 4)  # NASA: 4 degrees to 1
    controller.reset()
    assert surfaces(hold(controller, level, PilotCommand(yaw=side)))[2] == pytest.approx(30 * side)


def test_unwanted_motion_is_opposed(controller, sensed, surfaces):
    def reaction(**motion):
        controller.reset()
        controller.update(PilotCommand(), sensed(), DT_S)
        return surfaces(hold(controller, sensed(**motion), seconds=0.1))

    assert reaction(rates_degps=(0, 5, 0))[0] < -1  # nose rising: push it down
    assert reaction(rates_degps=(20, 0, 0))[1] < -1  # rolling right: roll left
    assert reaction(rates_degps=(0, 0, 5))[2] < -1  # swinging right: rudder left
    assert reaction(normal_g=2.0)[0] < -1  # too much g: ease off
    assert reaction(alpha_deg=6.0)[0] < -1  # alpha rose: stability
    # Air pushing to the left means the nose points left of the wind: turn right.
    assert reaction(side_g=-0.2)[2] > 1


def test_rolling_around_the_flight_path_is_not_treated_as_swinging(controller, sensed, surfaces):
    alpha_deg = 15.0
    controller.update(PilotCommand(), sensed(alpha_deg=alpha_deg), DT_S)
    p = 10.0
    matched = sensed(alpha_deg=alpha_deg, rates_degps=(p, 0, p * radians(alpha_deg)))
    _, aileron, rudder, _, _ = surfaces(hold(controller, matched, seconds=2))
    # What remains is the interconnect: 0.075 per degree of alpha.
    assert rudder == pytest.approx(0.075 * alpha_deg * aileron, abs=0.3)


@pytest.mark.parametrize(
    "alpha_deg, mach, ratio",
    [
        (10.0, 0.3, 0.75),  # slow: slope times alpha
        (10.0, 1.5, 0.75),  # the high-speed part is zero at 10 degrees
        (0.0, 1.5, -1.0),
        (0.0, 0.3, 0.0),
    ],
)
def test_aileron_rudder_interconnect(controller, sensed, surfaces, alpha_deg, mach, ratio):
    snapshot = sensed(alpha_deg=alpha_deg, mach=mach)
    _, aileron, rudder, _, _ = surfaces(hold(controller, snapshot, PilotCommand(roll=0.6)))
    assert aileron > 2
    assert rudder == pytest.approx(ratio * aileron, abs=0.05)


def test_pedals_fade_out_at_high_alpha_and_in_fast_rolls(controller, sensed, surfaces):
    def rudder(**flight):
        controller.reset()
        snapshot = sensed(**flight)
        without = surfaces(hold(controller, snapshot))[2]
        controller.reset()
        return surfaces(hold(controller, snapshot, PilotCommand(yaw=0.2)))[2] - without

    assert rudder() == pytest.approx(6.0, abs=0.01)
    assert rudder(alpha_deg=25.0) == pytest.approx(3.0, abs=0.01)
    assert rudder(rates_degps=(30.0, 0.0, 0.0)) == pytest.approx(3.0, abs=0.01)
    assert rudder(rates_degps=(45.0, 0.0, 0.0)) == pytest.approx(0.0, abs=0.01)


def test_spin_prevention_takes_over_above_29_degrees(controller, sensed, surfaces):
    spinning = sensed(alpha_deg=40.0, rates_degps=(0.0, 0.0, 10.0))
    pilot = PilotCommand(roll=1.0, yaw=1.0)
    _, aileron, rudder, _, _ = surfaces(hold(controller, spinning, pilot, seconds=1))
    # NASA: 8.34 x 0.12 degrees of aileron and 0.75 of rudder per degree per second.
    # Ailerons roll towards the yaw rate, the rudder works against it (pages 25-26).
    assert aileron == pytest.approx(8.34 * 0.12 * 10, abs=0.01)
    assert rudder == pytest.approx(-7.5, abs=0.01)


@pytest.mark.parametrize("alpha_deg, left_g", [(10, 8.0), (15, 8.0), (20.4, 6.26), (25, 0.18)])
def test_g_available_to_the_pilot_matches_nasa_figure_63(controller, sensed, alpha_deg, left_g):
    soft, hard = controller._pitch._alpha_limiter(alpha_deg, 0.0, _Sensors.read(sensed()))
    assert 8.0 - soft - hard == pytest.approx(left_g, abs=0.01)


def test_flap_follows_nasas_formula(controller, sensed, surfaces):
    def flap(alpha_deg, mach):
        controller.reset()
        return surfaces(hold(controller, sensed(alpha_deg=alpha_deg, mach=mach)))[4]

    assert flap(5.0, 0.5) == pytest.approx(1.38 * 5 - 9.05 * 0.7 * 0.25 + 1.45)
    assert flap(25.0, 0.3) == pytest.approx(25.0)
    assert flap(-5.0, 1.5) == pytest.approx(0.0)


def test_the_textbook_aircraft_gets_no_flap_or_differential_tail(sensed, surfaces):
    controller = create_flight_controller(FOLDER / "f16_validation.toml")
    outputs = hold(controller, sensed(alpha_deg=15.0), PilotCommand(roll=1.0))
    assert surfaces(outputs)[3:] == pytest.approx((0, 0))
    assert surfaces(outputs)[1] > 5


@pytest.mark.parametrize("aircraft, open_deg", [("f16", 60.0), ("f16_validation", 0.0)])
def test_speed_brake_opens_fully_or_not_at_all(sensed, aircraft, open_deg):
    controller = create_flight_controller(FOLDER / f"{aircraft}.toml")
    closed = controller.update(PilotCommand(), sensed(), DT_S)
    opened = controller.update(PilotCommand(speedbrake=True), sensed(), DT_S)
    assert closed.speedbrake_rad == 0.0
    assert opened.speedbrake_rad == pytest.approx(radians(open_deg))


def test_the_first_request_allows_for_a_turn_already_under_way(controller, sensed, surfaces):
    """The computer only reacts to CHANGES of pitch rate, so a steady one is no surprise."""
    turning = sensed(rates_degps=(0, 10, 0), normal_g=3.0)
    assert surfaces(hold(controller, turning, seconds=DT_S))[0] == pytest.approx(0.0, abs=0.7)


def test_a_sudden_change_of_g_is_met_with_three_times_the_force(controller, sensed, surfaces):
    """The lead filter of figure 62 reacts three times as strongly to anything new."""
    controller.update(PilotCommand(), sensed(pressure_kpa=5.0), DT_S)
    felt = sensed(pressure_kpa=5.0, normal_g=cos(radians(2.0)) + 1.0)
    requests = [surfaces(controller.update(PilotCommand(), felt, 1e-3))[0] for _ in range(80)]
    # 1.5 degrees of tail per g. The peak stays below 4.5: the g sensor is smoothed a little.
    assert 3.5 < -min(requests) < 4.5


def test_the_notch_filter_removes_shaking_at_its_own_frequency(controller, sensed, surfaces):
    """Figure 64: at 40 radians per second only (64 / 80) / 2 = 40% gets through."""
    step_s = 1e-3

    def strongest_aileron(speed_per_s):
        controller.reset()
        controller.update(PilotCommand(), sensed(), step_s)
        requests = []
        for i in range(2000):
            shaking = sensed(rates_degps=(10 * sin(speed_per_s * i * step_s), 0, 0))
            requests.append(surfaces(controller.update(PilotCommand(), shaking, step_s))[1])
        return max(requests[1000:])

    for speed_per_s in (4.0, 40.0, 60.0):
        s = 1j * speed_per_s
        notch = (4 * s**2 + 64 * s + 6400) / (s**2 + 80 * s + 6400)
        expected = 0.12 * 10 * abs(notch * 50 / (s + 50))
        assert strongest_aileron(speed_per_s) == pytest.approx(expected, rel=0.03)


def graph(controller, name, *points):
    read = getattr(controller._pitch._gains, name)
    return [read(point) for point in points]


def test_pitch_graphs_against_dynamic_pressure(controller):
    """Read from the figures again, so that a slip in the file does not go unnoticed."""
    figure_62b = graph(controller, "min_increment_g_by_kpa", 0.0, 1.6, 5.2, 8.8, 50.0)
    assert figure_62b == pytest.approx([-1.0, -1.0, -2.5, -4.0, -4.0])
    figure_62c = graph(controller, "alpha_limit_rate_gain_by_kpa", 0.0, 5.0, 10.1, 15.2, 50.0)
    assert figure_62c == pytest.approx([1.0, 1.0, 0.675, 0.35, 0.35])
    figure_62d = graph(controller, "loop_gain_by_kpa", 5.0, 12.2, 27.7, 43.2, 56.0)
    assert figure_62d == pytest.approx([1.0, 1.0, 0.725, 0.45, 0.45])
    ours = graph(controller, "loop_gain_by_kpa", 60.0, 80.0, 100.0)
    assert 0.45 > ours[0] > ours[1] > ours[2] > 0.19


@pytest.mark.parametrize(
    "pressure_kpa, share", [(61, 0.36), (77, 0.285), (90, 0.225), (110, 0.185)]
)
def test_the_tail_reacts_as_much_as_chosen_at_high_speed(
    controller, sensed, surfaces, pressure_kpa, share
):
    """Ours, above NASA's graph. More would let the tail shake, less would be needlessly slow."""

    def reaction_deg(pressure_kpa):
        controller.reset()
        controller.update(PilotCommand(), sensed(pressure_kpa=pressure_kpa), DT_S)
        pulled = sensed(pressure_kpa=pressure_kpa, normal_g=1.5)
        return surfaces(controller.update(PilotCommand(), pulled, DT_S))[0]

    assert reaction_deg(pressure_kpa) == pytest.approx(share * reaction_deg(5.0), rel=0.05)


@pytest.mark.parametrize(
    "pressure_kpa, share", [(48, 1.0), (61, 0.8), (77, 0.7), (90, 0.62), (105, 0.55)]
)
def test_the_rudder_reacts_as_much_as_chosen_at_high_speed(
    controller, sensed, surfaces, pressure_kpa, share
):
    """NASA's value is 1 at every speed. Ours falls above 48 kPa, so that nothing shakes."""

    def reaction_deg(pressure_kpa):
        controller.reset()
        pushed = sensed(pressure_kpa=pressure_kpa, side_g=0.2)
        return surfaces(controller.update(PilotCommand(), pushed, DT_S))[2]

    assert reaction_deg(20.0) < -1
    assert reaction_deg(pressure_kpa) == pytest.approx(share * reaction_deg(20.0), rel=0.05)


def test_less_negative_g_is_allowed_when_slow(controller, sensed, surfaces):
    def push(pressure_kpa):
        controller.reset()
        slow = sensed(alpha_deg=0.0, pressure_kpa=pressure_kpa)
        return surfaces(hold(controller, slow, PilotCommand(pitch=-1.0), seconds=0.3))[0]

    assert push(8.8) < -3
    assert push(8.8) == pytest.approx(4 * push(1.6), rel=0.1)  # -4 g against -1 g


def test_the_alpha_limiter_acts_earlier_when_the_nose_rises_quickly(controller, sensed):
    """0.7 x the graph of figure 62(c) x the pitch rate counts as extra alpha."""

    def g_taken_away(pressure_kpa):
        sensors = _Sensors.read(sensed(pressure_kpa=pressure_kpa))
        return controller._pitch._alpha_limiter(15.0, 5.0, sensors)[0]

    assert g_taken_away(5.0) == pytest.approx(0.322 * 0.7 * 1.0 * 5)
    assert g_taken_away(15.2) == pytest.approx(0.322 * 0.7 * 0.35 * 5)


def test_rolling_counts_as_extra_alpha_only_after_a_while(controller, sensed, surfaces):
    """Figure 28: 0.15 per degree per second through a filter of 0.67 per second."""
    pitch = controller._pitch
    controller.update(PilotCommand(), sensed(), DT_S)
    hold(controller, sensed(rates_degps=(50.0, 0.0, 0.0)), seconds=1.0)
    rolling_degps = pitch._rolling.update(50.0, 1e-9)
    assert rolling_degps == pytest.approx(50 * (1 - exp(-0.67)), rel=0.01)
    assert pitch._pseudo_alpha(rolling_degps) == pytest.approx(0.15 * rolling_degps - 3, abs=0.01)


def test_the_pitch_override_moves_the_tail_with_the_stick(controller, sensed, surfaces):
    """The "pitch rocker" of TP-1538, page 27: no feedback, no limiter, full movement."""
    stalled = sensed(alpha_deg=57.0, rates_degps=(0.0, 12.0, 0.0), pressure_kpa=2.0)

    def tail(pitch, override):
        command = PilotCommand(pitch=pitch, pitch_override=override)
        return surfaces(hold(controller, stalled, command, seconds=1.0))[0]

    assert tail(1.0, False) == pytest.approx(-25)  # the limiter holds the nose down
    for pitch in (1.0, 0.4, 0.0, -0.4, -1.0):
        assert tail(pitch, True) == pytest.approx(25 * pitch, abs=0.01)
    assert tail(1.0, False) == pytest.approx(-25)


@pytest.mark.parametrize("alpha_deg", [-20.0, 2.0, 15.0, 28.9])
def test_the_pitch_override_leaves_the_limits_alone_in_normal_flight(alpha_deg, sensed):
    def requests(override):
        controller = create_flight_controller(FOLDER / "f16.toml")
        command = PilotCommand(pitch=1.0, pitch_override=override)
        flying = sensed(alpha_deg=alpha_deg, normal_g=3.0)
        return [controller.update(command, flying, DT_S) for _ in range(120)]

    assert requests(True) == requests(False)


@pytest.mark.parametrize("alpha_deg", [30.0, -30.0])
def test_the_pitch_override_works_from_29_degrees_in_both_directions(
    controller, sensed, surfaces, alpha_deg
):
    stalled = sensed(alpha_deg=alpha_deg, pressure_kpa=2.0)
    for pitch in (0.4, 0.0, -0.4):
        command = PilotCommand(pitch=pitch, pitch_override=True)
        tail_deg = surfaces(hold(controller, stalled, command, seconds=1.0))[0]
        assert tail_deg == pytest.approx(25 * pitch, abs=0.01)


def test_the_pitch_override_does_not_make_the_tail_jump(controller, sensed, surfaces):
    stalled = sensed(alpha_deg=57.0, pressure_kpa=2.0)
    before = surfaces(hold(controller, stalled, PilotCommand(pitch=1.0), seconds=2))[0]
    for held in (True, False):
        for _ in range(60):
            command = PilotCommand(pitch=1.0, pitch_override=held)
            now = surfaces(controller.update(command, stalled, DT_S))[0]
            assert abs(now - before) < 2.0  # 50 degrees apart, but never faster than this
            before = now
    assert before == pytest.approx(-25)


@pytest.mark.parametrize("broken", [nan, inf, -inf])
def test_broken_stick_numbers_count_as_released(sensed, broken):
    def fly(*axes):
        controller = create_flight_controller(FOLDER / "f16.toml")
        return hold(controller, sensed(alpha_deg=5.0), PilotCommand(*axes))

    assert fly(broken, 0.5, 0.0, 0.7) == fly(0.0, 0.5, 0.0, 0.7)
    assert fly(0.5, broken, broken, broken) == fly(0.5, 0.0, 0.0, 0.0)


def test_throttle_passes_through(controller, sensed):
    outputs = controller.update(PilotCommand(throttle=0.7, afterburner=True), sensed(), DT_S)
    assert outputs.throttle == (0.7, 0.7)
    assert outputs.afterburner


def test_reset_forgets_everything(controller, sensed):
    snapshot = sensed(alpha_deg=8.0)
    fresh = [controller.update(PilotCommand(pitch=0.4), snapshot, DT_S) for _ in range(60)]
    wild = sensed(alpha_deg=35.0, rates_degps=(200, -50, 40), normal_g=6.0, side_g=1.0)
    hold(controller, wild, PilotCommand(1.0, -1.0, 1.0), seconds=3)
    controller.reset()
    again = [controller.update(PilotCommand(pitch=0.4), snapshot, DT_S) for _ in range(60)]
    assert fresh == again


@pytest.mark.parametrize("step_hz", [60, 1000])
def test_the_step_rate_hardly_matters(controller, sensed, surfaces, step_hz):
    def fly(rate):
        controller.reset()
        controller.update(PilotCommand(), sensed(), 1 / rate)
        moving = sensed(alpha_deg=4.0, rates_degps=(20.0, 2.0, 3.0), normal_g=1.3)
        return surfaces(hold(controller, moving, PilotCommand(0.2, 0.5, 0.1), 0.4, rate))

    # The tail may differ by one step of the integral.
    assert fly(step_hz) == pytest.approx(fly(120), abs=0.5)


def test_an_unreachable_command_does_not_wind_up(controller, sensed, surfaces):
    """However long the pilot pulls in vain, the tail lets go equally fast afterwards."""

    def after_letting_go(seconds):
        controller.reset()
        stuck = sensed(controls=ControlOutputs(tail_symmetric_rad=radians(25.0)))
        outputs = hold(controller, stuck, PilotCommand(pitch=1.0), seconds)
        assert surfaces(outputs)[0] == pytest.approx(25.0)
        return surfaces(hold(controller, sensed(normal_g=3.0), PilotCommand(), 0.6))[0]

    assert after_letting_go(20) == pytest.approx(after_letting_go(4), abs=0.1)
    assert after_letting_go(20) < 12


@pytest.mark.parametrize("alpha_deg", [-180.0, -90.0, 0.0, 90.0, 180.0])
def test_nonsense_flight_conditions_give_limited_finite_requests(controller, sensed, alpha_deg):
    odd = sensed(
        alpha_deg=alpha_deg,
        rates_degps=(900.0, -900.0, 900.0),
        normal_g=0.0,
        pressure_kpa=0.0,
        mach=0.0,
        airspeed_mps=0.0,
    )
    outputs = hold(controller, odd, PilotCommand(5.0, -5.0, 5.0), seconds=2)
    tail, differential, aileron, _, rudder, _, flap, *_ = astuple(outputs)
    assert all(isfinite(angle) for angle in (tail, differential, aileron, rudder, flap))
    assert abs(tail) <= radians(25.001)
    assert abs(aileron) <= radians(21.501)
    assert abs(rudder) <= radians(30.001)
    assert 0 <= flap <= radians(25.001)


def test_paused_steps_change_nothing(controller, sensed):
    hold(controller, sensed(), PilotCommand(pitch=0.5))
    before = controller.update(PilotCommand(pitch=0.5), sensed(), 0.0)
    assert controller.update(PilotCommand(pitch=0.5), sensed(), 0.0) == before


@pytest.mark.parametrize("step_hz", [60, 120, 1000])
@pytest.mark.parametrize("wanted", [300.0, -300.0])
def test_eased_command_matches_a_fine_integration_of_figure_64(step_hz, wanted):
    """y' = 10 (wanted - 6 max(0, y - f) - y), f' = 20 (y - f), then release after 1 s."""
    box = _EasedCommand(10.0, 6.0, 20.0)
    y = f = 0.0
    side, fine_s = (1 if wanted > 0 else -1), 1e-4
    for tenth in range(20):
        target = wanted if tenth < 10 else 0.0
        for _ in range(1000):
            held = 6.0 * side * max(0.0, side * (y - f))
            y, f = y + 10 * (target - held - y) * fine_s, f + 20 * (y - f) * fine_s
        for _ in range(step_hz // 10):
            value = box.update(target, 1 / step_hz)
        assert value == pytest.approx(y, abs=15 if step_hz < 1000 else 3)
