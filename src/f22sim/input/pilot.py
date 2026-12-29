"""Combines the joystick and the keyboard into one PilotCommand.

Who controls what:
- Pitch and roll: the joystick while its status is OK, otherwise the arrow keys.
  They are never mixed. `PilotCommand.source` says which one is in charge.
- Yaw: the rudder keys always work. IMU yaw, if switched on, is added to them.
- Throttle, afterburner, speed brake and pitch override: always the keyboard, so losing the
  stick changes nothing.

The stick is centred on its first good sample after connecting or restarting, and
when the pilot presses the recentre key. That key does nothing without a working stick.
"""

from typing import Protocol

from f22sim.contracts import (
    STICK_FLAG_COMPASS,
    STICK_FLAG_IMU,
    ControlSettings,
    InputSource,
    KeyState,
    PilotCommand,
    StickSample,
    StickStatus,
)
from f22sim.input.mapping import tilt_to_command
from f22sim.input.receiver import LinkState


class StickSource(Protocol):
    """What PilotInput needs from the joystick. StickReader is the real one."""

    @property
    def state(self) -> LinkState: ...

    def close(self) -> None: ...


def stick_status(link: LinkState, now_s: float, stale_after_s: float) -> StickStatus:
    if not link.connected:
        return StickStatus.NOT_CONNECTED
    if link.failed:
        return StickStatus.FAULT
    if link.sample is None:
        return StickStatus.CALIBRATING
    if now_s - link.sample.received_s >= stale_after_s:
        return StickStatus.STALE
    if link.sample.flags & STICK_FLAG_IMU:
        return StickStatus.FAULT
    return StickStatus.OK


class PilotInput:
    """The InputSystem used by app. `stick` is None when the joystick is switched off."""

    def __init__(self, settings: ControlSettings, stick: StickSource | None) -> None:
        self._settings = settings
        self._stick = stick
        self._centre: StickSample | None = None
        self._centred_session = 0
        self._key_pitch = 0.0
        self._key_roll = 0.0
        self._key_yaw = 0.0
        self._throttle = 0.0
        self._afterburner = False
        self._speedbrake = False

    def reset(self, throttle: float) -> None:
        self._throttle = _clamp(throttle, 0.0, 1.0)
        self._afterburner = False
        self._speedbrake = False
        self._key_pitch = self._key_roll = self._key_yaw = 0.0

    def close(self) -> None:
        if self._stick is not None:
            self._stick.close()

    def update(self, keys: KeyState, now_s: float, dt_s: float) -> PilotCommand:
        link = self._stick.state if self._stick is not None else LinkState()
        status = stick_status(link, now_s, self._settings.joystick.stale_after_s)
        stick_ok = status is StickStatus.OK

        self._update_keyboard(keys, dt_s, stick_ok)
        pitch, roll, yaw = self._key_pitch, self._key_roll, self._key_yaw
        if stick_ok:
            self._update_centre(link, "recentre" in keys.pressed)
            pitch, roll, imu_yaw = self._read_stick(link.sample)
            yaw = _clamp(yaw + imu_yaw, -1.0, 1.0)

        return PilotCommand(
            pitch=pitch,
            roll=roll,
            yaw=yaw,
            throttle=self._throttle,
            afterburner=self._afterburner,
            speedbrake=self._speedbrake,
            pitch_override="pitch_override" in keys.held,
            source=InputSource.JOYSTICK if stick_ok else InputSource.KEYBOARD,
            stick_status=status,
        )

    def _update_centre(self, link: LinkState, recentre: bool) -> None:
        if recentre or self._centre is None or link.session != self._centred_session:
            self._centre = link.sample
            self._centred_session = link.session

    def _read_stick(self, sample: StickSample) -> tuple[float, float, float]:
        joystick, centre = self._settings.joystick, self._centre
        pitch = tilt_to_command(sample.pitch_rad, centre.pitch_rad, joystick.invert_pitch, joystick)
        roll = tilt_to_command(sample.roll_rad, centre.roll_rad, joystick.invert_roll, joystick)
        yaw = 0.0
        if joystick.use_imu_yaw and not sample.flags & STICK_FLAG_COMPASS:
            yaw = tilt_to_command(sample.yaw_rad, centre.yaw_rad, joystick.invert_yaw, joystick)
        return pitch, roll, yaw

    def _update_keyboard(self, keys: KeyState, dt_s: float, stick_ok: bool) -> None:
        # dt_s is 0 while paused, so nothing below may change then.
        if dt_s <= 0.0:
            return
        keyboard = self._settings.keyboard
        change = keyboard.throttle_rate_per_s * dt_s
        direction = _direction(keys, "throttle_down", "throttle_up")
        self._throttle = _clamp(self._throttle + direction * change, 0.0, 1.0)
        # Only a request: physics lights it at full throttle.
        if "afterburner" in keys.pressed:
            self._afterburner = not self._afterburner
        if "speedbrake" in keys.pressed:
            self._speedbrake = not self._speedbrake

        step = keyboard.stick_rate_per_s * dt_s
        self._key_yaw = _move_towards(
            self._key_yaw, _direction(keys, "rudder_left", "rudder_right"), step
        )
        if stick_ok:
            self._key_pitch = self._key_roll = 0.0  # the backup stick starts from the centre
        else:
            self._key_pitch = _move_towards(
                self._key_pitch, _direction(keys, "pitch_down", "pitch_up"), step
            )
            self._key_roll = _move_towards(
                self._key_roll, _direction(keys, "roll_left", "roll_right"), step
            )


def _direction(keys: KeyState, negative: str, positive: str) -> int:
    """-1, 0 or 1. Holding both keys cancels out."""
    return (positive in keys.held) - (negative in keys.held)


def _move_towards(value: float, target: float, step: float) -> float:
    return value + _clamp(target - value, -step, step)


def _clamp(value: float, low: float, high: float) -> float:
    return max(low, min(high, value))
