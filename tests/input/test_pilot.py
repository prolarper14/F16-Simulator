from dataclasses import replace
from math import radians

import pytest

from f22sim.contracts import InputSource, KeyState, StickSample, StickStatus
from f22sim.input import create_input
from f22sim.input.pilot import PilotInput
from f22sim.input.receiver import LinkState

NO_KEYS = KeyState()


class ManualStick:
    """A stick whose state the test sets by hand."""

    def __init__(self):
        self.state = LinkState()
        self.closed = False

    def close(self):
        self.closed = True

    def tilt(self, roll=0.0, pitch=0.0, yaw=0.0, flags=0, at_s=0.0, session=1):
        sample = StickSample(0, at_s, radians(roll), radians(pitch), radians(yaw), flags)
        self.state = LinkState(connected=True, session=session, sample=sample)


@pytest.fixture
def stick():
    return ManualStick()


@pytest.fixture
def pilot(settings, stick):
    return PilotInput(settings, stick)


def hold(*actions):
    return KeyState(held=frozenset(actions))


def press(*actions):
    return KeyState(pressed=frozenset(actions))


# --- joystick ---


def test_tilting_right_and_back_gives_positive_roll_and_pitch(pilot, stick):
    stick.tilt()
    pilot.update(NO_KEYS, 0.0, 0.01)
    stick.tilt(roll=20, pitch=10)
    command = pilot.update(NO_KEYS, 0.0, 0.01)
    assert command.roll > command.pitch > 0
    assert command.yaw == 0
    assert command.source is InputSource.JOYSTICK
    assert command.stick_status is StickStatus.OK


def test_the_first_good_sample_becomes_the_centre(pilot, stick):
    stick.tilt(roll=90, flags=1)  # a faulty reading must not be used
    pilot.update(NO_KEYS, 0.0, 0.01)
    stick.tilt(roll=8, pitch=-5)
    command = pilot.update(NO_KEYS, 0.0, 0.01)
    assert (command.roll, command.pitch) == (0, 0)


def test_centres_again_after_reconnecting_but_not_after_a_short_silence(pilot, stick):
    stick.tilt()
    pilot.update(NO_KEYS, 0.0, 0.01)
    pilot.update(NO_KEYS, 1.0, 0.01)  # stale
    stick.tilt(roll=20, at_s=1.1)
    assert pilot.update(NO_KEYS, 1.1, 0.01).roll > 0
    stick.tilt(roll=20, at_s=1.1, session=2)
    assert pilot.update(NO_KEYS, 1.1, 0.01).roll == 0


def test_recentre_works_even_while_paused(pilot, stick):
    stick.tilt()
    pilot.update(NO_KEYS, 0.0, 0.01)
    stick.tilt(roll=20)
    assert pilot.update(NO_KEYS, 0.0, 0.0).roll > 0
    assert pilot.update(press("recentre"), 0.0, 0.0).roll == 0


def test_inversion_settings(settings, stick):
    joystick = replace(
        settings.joystick, invert_pitch=True, invert_roll=True, invert_yaw=True, use_imu_yaw=True
    )
    pilot = PilotInput(replace(settings, joystick=joystick), stick)
    stick.tilt()
    pilot.update(NO_KEYS, 0.0, 0.01)
    stick.tilt(20, 20, 20)
    command = pilot.update(NO_KEYS, 0.0, 0.01)
    assert command.roll == command.pitch == command.yaw < 0


# --- status ---


@pytest.mark.parametrize(
    ("link", "status"),
    [
        (LinkState(), StickStatus.NOT_CONNECTED),
        (LinkState(connected=True), StickStatus.CALIBRATING),
        (LinkState(connected=True, failed=True), StickStatus.FAULT),
    ],
)
def test_status_without_samples(pilot, stick, link, status):
    stick.state = link
    command = pilot.update(NO_KEYS, 0.0, 0.01)
    assert command.stick_status is status
    assert command.source is InputSource.KEYBOARD


def test_a_silent_stick_goes_neutral_after_250_ms_and_keeps_the_throttle(pilot, stick):
    pilot.reset(0.7)
    stick.tilt()
    pilot.update(NO_KEYS, 0.0, 0.01)
    stick.tilt(roll=30, pitch=30)
    assert pilot.update(NO_KEYS, 0.24, 0.01).stick_status is StickStatus.OK
    command = pilot.update(NO_KEYS, 0.25, 0.01)
    assert command.stick_status is StickStatus.STALE
    assert (command.pitch, command.roll, command.yaw) == (0, 0, 0)
    assert command.throttle == 0.7


def test_an_imu_fault_makes_the_stick_neutral(pilot, stick):
    stick.tilt()
    pilot.update(NO_KEYS, 0.0, 0.01)
    stick.tilt(roll=30, flags=1)
    command = pilot.update(NO_KEYS, 0.0, 0.01)
    assert command.stick_status is StickStatus.FAULT
    assert command.roll == 0


def test_silence_after_an_imu_fault_is_stale(pilot, stick):
    stick.tilt(flags=1)
    assert pilot.update(NO_KEYS, 0.1, 0.01).stick_status is StickStatus.FAULT
    assert pilot.update(NO_KEYS, 0.3, 0.01).stick_status is StickStatus.STALE


# --- yaw ---


def test_imu_yaw_is_used_only_when_switched_on(settings, stick):
    def yaw_after_turning(use_imu_yaw, flags=0):
        joystick = replace(settings.joystick, use_imu_yaw=use_imu_yaw)
        pilot = PilotInput(replace(settings, joystick=joystick), stick)
        stick.tilt(yaw=170, flags=flags)
        pilot.update(NO_KEYS, 0.0, 0.01)
        stick.tilt(yaw=-170, flags=flags)
        command = pilot.update(NO_KEYS, 0.0, 0.01)
        assert command.stick_status is StickStatus.OK
        return command.yaw

    assert yaw_after_turning(True) > 0  # 20 degrees right, through 180
    assert yaw_after_turning(False) == 0
    assert yaw_after_turning(True, flags=4) == 0  # no compass


def test_rudder_keys_work_with_the_joystick(pilot, stick):
    stick.tilt()
    assert pilot.update(hold("rudder_right"), 0.0, 1.0).yaw == 1
    assert pilot.update(hold("rudder_left"), 0.0, 1.0).yaw == -1
    assert pilot.update(NO_KEYS, 0.0, 1.0).yaw == 0


def test_imu_yaw_and_rudder_keys_are_added_and_limited(settings, stick):
    joystick = replace(settings.joystick, use_imu_yaw=True)
    pilot = PilotInput(replace(settings, joystick=joystick), stick)
    stick.tilt()
    pilot.update(NO_KEYS, 0.0, 0.01)
    stick.tilt(yaw=20)
    imu_only = pilot.update(NO_KEYS, 0.0, 0.01).yaw
    assert 0 < imu_only < 0.7
    both = pilot.update(hold("rudder_right"), 0.0, 0.1).yaw  # keys reach 0.3 in 0.1 s
    assert both == pytest.approx(imu_only + 0.3)
    assert pilot.update(hold("rudder_right"), 0.0, 1.0).yaw == 1
    stick.tilt(yaw=-60)
    assert pilot.update(hold("rudder_left"), 0.0, 1.0).yaw == -1


# --- keyboard ---


def test_arrow_keys_are_the_backup_stick(pilot):
    command = pilot.update(hold("pitch_up", "roll_left"), 0.0, 0.1)
    assert command.pitch == pytest.approx(0.3)  # 3 per second for 0.1 s
    assert command.roll == pytest.approx(-0.3)
    assert command.source is InputSource.KEYBOARD
    command = pilot.update(hold("pitch_up", "pitch_down"), 0.0, 1.0)
    assert (command.pitch, command.roll) == (0, 0)


def test_arrow_keys_do_nothing_while_the_joystick_works(pilot, stick):
    pilot.update(hold("pitch_up"), 0.0, 1.0)
    stick.tilt()
    assert pilot.update(hold("pitch_up"), 0.0, 1.0).pitch == 0
    stick.state = LinkState()
    assert pilot.update(NO_KEYS, 0.0, 0.01).pitch == 0  # the old deflection is gone


def test_throttle_moves_at_the_set_rate_and_stops_at_the_ends(pilot):
    assert pilot.update(hold("throttle_up"), 0.0, 1.0).throttle == pytest.approx(0.5)
    assert pilot.update(hold("throttle_up"), 0.0, 9.0).throttle == 1.0
    assert pilot.update(hold("throttle_down"), 0.0, 9.0).throttle == 0.0


def test_afterburner_toggles_and_reset_switches_it_off(pilot):
    assert pilot.update(press("afterburner"), 0.0, 0.01).afterburner
    assert pilot.update(NO_KEYS, 0.0, 0.01).afterburner
    assert not pilot.update(press("afterburner"), 0.0, 0.01).afterburner
    pilot.update(press("afterburner"), 0.0, 0.01)
    pilot.update(hold("pitch_up"), 0.0, 1.0)
    pilot.reset(0.4)
    command = pilot.update(NO_KEYS, 0.0, 0.0)
    assert not command.afterburner
    assert command.throttle == 0.4
    assert command.pitch == 0


def test_nothing_on_the_keyboard_moves_while_paused(pilot):
    before = pilot.update(hold("rudder_left", "roll_left", "throttle_up"), 0.0, 0.1)
    keys = KeyState(
        held=frozenset({"throttle_up", "rudder_right", "pitch_up"}),
        pressed=frozenset({"afterburner"}),
    )
    assert pilot.update(keys, 0.0, 0.0) == before


# --- creating and closing ---


def test_a_disabled_joystick_starts_no_reader(settings):
    pilot = create_input(replace(settings, joystick=replace(settings.joystick, enabled=False)))
    assert pilot.update(NO_KEYS, 0.0, 0.01).stick_status is StickStatus.NOT_CONNECTED
    pilot.close()


def test_closing_closes_the_stick(pilot, stick):
    pilot.close()
    assert stick.closed


def test_speedbrake_toggles_and_reset_closes_it(pilot):
    assert pilot.update(press("speedbrake"), 0.0, 0.01).speedbrake
    assert pilot.update(NO_KEYS, 0.0, 0.01).speedbrake
    assert not pilot.update(press("speedbrake"), 0.0, 0.01).speedbrake
    pilot.update(press("speedbrake"), 0.0, 0.01)
    pilot.reset(0.5)
    assert not pilot.update(NO_KEYS, 0.0, 0.01).speedbrake


def test_the_pitch_override_works_only_while_held(pilot, stick):
    stick.tilt()
    assert not pilot.update(press("pitch_override"), 0.0, 0.01).pitch_override
    assert pilot.update(hold("pitch_override"), 0.0, 0.01).pitch_override
    assert not pilot.update(NO_KEYS, 0.0, 0.01).pitch_override
