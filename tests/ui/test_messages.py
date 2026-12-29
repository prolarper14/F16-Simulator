from dataclasses import replace

import pytest
from panda3d.core import LPoint2f, LPoint3f

from f22sim.contracts import (
    AircraftState,
    FlightWarning,
    InputSource,
    KeyState,
    PilotCommand,
    SimSnapshot,
    StickStatus,
    ViewFrame,
)
from f22sim.ui import create_ui
from f22sim.ui.messages import message_text, status_text

STATE = AircraftState((0.0, 0.0, -3048.0), (200.0, 0.0, 0.0), (1.0, 0.0, 0.0, 0.0))
SNAPSHOT = SimSnapshot(0.0, 0, STATE, 205.8, 0.62, 2e4, 0.0873, 0.0, 4.2, 3048.0, 0.0, 3048.0)
FLYING = ViewFrame(SNAPSHOT, PilotCommand(throttle=0.5), KeyState(), 0.016)


def test_shows_speed_height_and_throttle_in_pilot_units():
    text = status_text(FLYING)
    for part in ("400 kt", "Mach 0.62", "10000 ft", "4.2 g", "alpha 5 deg", "throttle 50%"):
        assert part in text


@pytest.mark.parametrize(
    ("command", "message"),
    [
        (PilotCommand(), "no joystick - steer with the arrow keys"),
        (PilotCommand(stick_status=StickStatus.CALIBRATING), "hold it still"),
        (PilotCommand(throttle=0.5, afterburner=True), "afterburner needs 100%"),
        (PilotCommand(throttle=1.0, afterburner=True), "100% + afterburner"),
        (PilotCommand(throttle=0.997, afterburner=True), "99% (afterburner needs 100%)"),
        (PilotCommand(speedbrake=True), "SPEED BRAKE"),
        (PilotCommand(pitch_override=True), "PITCH OVERRIDE"),
        (PilotCommand(stick_status=StickStatus.OK), "steering with the arrow keys"),
        (PilotCommand(stick_status=StickStatus.STALE), "stopped sending"),
        (PilotCommand(stick_status=StickStatus.FAULT), "reports a fault"),
    ],
)
def test_tells_the_pilot_what_is_on(command, message):
    assert message in status_text(replace(FLYING, command=command))


def test_a_working_joystick_needs_no_note():
    command = PilotCommand(source=InputSource.JOYSTICK, stick_status=StickStatus.OK)
    assert "arrow keys" not in status_text(replace(FLYING, command=command))


def test_lists_the_keys_only_at_the_start_of_a_flight():
    assert "P pause" in status_text(FLYING)
    later = replace(SNAPSHOT, time_s=60.0)
    assert "P pause" not in status_text(replace(FLYING, snapshot=later))


def test_shows_warnings_pause_and_crash():
    warned = replace(SNAPSHOT, warnings=frozenset({FlightWarning.STALL}))
    assert "STALL" in status_text(replace(FLYING, snapshot=warned))
    assert message_text(FLYING) == ""
    assert "PAUSED" in message_text(replace(FLYING, paused=True))
    crashed = replace(FLYING, snapshot=replace(warned, crashed=True, altitude_m=-1.0))
    assert "HIT THE GROUND" in message_text(crashed)
    assert "STALL" not in status_text(crashed)
    assert " 0 ft" in status_text(crashed)


def test_broken_numbers_are_shown_as_dashes():
    broken = replace(SNAPSHOT, altitude_m=float("nan"), alpha_rad=float("inf"))
    text = status_text(
        replace(FLYING, snapshot=broken, command=PilotCommand(throttle=float("nan")))
    )
    assert "-- ft" in text and "alpha -- deg" in text and "throttle --%" in text


def test_in_the_cockpit_the_corner_does_not_repeat_the_hud(cockpit, make_frame):
    corner = cockpit.ui._messages._status
    frame = make_frame(command=PilotCommand(throttle=0.5, speedbrake=True))
    cockpit.show(frame)
    assert cockpit.ui.hud_is_seen
    inside = corner.getText()
    cockpit.show(replace(frame, keys=KeyState(pressed=frozenset({"camera"}))))
    assert not cockpit.ui.hud_is_seen
    outside = corner.getText()
    cockpit.show(replace(frame, keys=KeyState(pressed=frozenset({"camera"}))))
    assert cockpit.ui.hud_is_seen
    for part in ("kt", "ft", "Mach", " g "):
        assert part in outside and part not in inside
    for part in ("throttle 50%", "SPEED BRAKE", "alpha", "arrow keys"):
        assert part in outside and part in inside


def test_an_aircraft_without_glass_keeps_all_the_text(base, make_frame):
    ui = create_ui(base, None)
    ui.update(make_frame())
    assert not ui.hud_is_seen
    assert "kt true" in ui._messages._status.getText()
    assert not ui.hud.getChildren()


def test_the_stall_warning_is_large_in_both_views(cockpit, make_frame):
    stall = cockpit.ui._messages._stall
    cockpit.show(make_frame())
    assert stall.isHidden()
    for _ in range(2):
        cockpit.show(make_frame(warnings=[FlightWarning.STALL], press=["camera"]))
        assert not stall.isHidden()
    cockpit.show(make_frame(warnings=[FlightWarning.STALL], paused=True))
    assert stall.isHidden()  # the pause message is there instead


@pytest.mark.parametrize("shape", [1.0, 5 / 4, 4 / 3, 16 / 10, 16 / 9, 21 / 9])
def test_the_big_messages_stay_below_the_hud_glass(cockpit, make_frame, shape):
    """shape: the window's width divided by its height."""
    base = cockpit.base
    lens, before = base.camLens, base.camLens.getAspectRatio()
    lens.setAspectRatio(shape)
    warned = make_frame(warnings=[FlightWarning.STALL])
    cockpit.show(warned)
    lowest = LPoint2f()
    corner = LPoint3f(*cockpit.glass.lower_left)
    assert lens.project(base.cam.getRelativePoint(cockpit.ui.hud, corner), lowest)
    lens.setAspectRatio(before)
    # In a window at least as wide as high, both heights go from -1 to 1.
    messages = cockpit.ui._messages
    tops = [messages._stall.getTightBounds(base.aspect2d)[1].z]
    cockpit.show(replace(warned, paused=True))
    tops.append(messages._message.getTightBounds(base.aspect2d)[1].z)
    assert max(tops) < lowest.y
