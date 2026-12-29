"""Words on the screen itself: status in a corner, big messages in the middle."""

from math import floor, isfinite

from direct.gui.OnscreenText import OnscreenText
from direct.showbase.ShowBase import ShowBase
from panda3d.core import TextNode

from f22sim.contracts import FlightWarning, InputSource, StickStatus, ViewFrame
from f22sim.contracts.units import degrees, metres_to_feet, mps_to_knots

_KEY_HELP_S = 10.0  # how long each flight starts with the list of keys
_KEY_HELP = (
    "Shift/Ctrl throttle   B afterburner   Space speed brake\n"
    "V view   C centre joystick   P pause   R restart   Esc quit"
)
_JOYSTICK_NOTES = {
    StickStatus.NOT_CONNECTED: "no joystick - steer with the arrow keys",
    StickStatus.CALIBRATING: "joystick is calibrating - hold it still",
    StickStatus.STALE: "joystick stopped sending - steer with the arrow keys",
    StickStatus.FAULT: "joystick reports a fault - steer with the arrow keys",
}
# Below the HUD glass in the cockpit, also in a square window; above the aircraft outside. Tuned.
_STALL_HEIGHT = {True: 0.02, False: 0.45}


def _number(value: float, decimals: int = 0) -> str:
    return f"{value:.{decimals}f}" if isfinite(value) else "--"


def status_text(frame: ViewFrame, on_hud: bool = False) -> str:
    """on_hud: the pilot sees the HUD, so leave out what it shows already."""
    snapshot, command = frame.snapshot, frame.command
    # Rounded down, because the afterburner needs the full 100%.
    percent = floor(100 * command.throttle) if isfinite(command.throttle) else "--"
    thrust = f"throttle {percent}%"
    if command.afterburner:
        thrust += " + afterburner" if command.throttle >= 1.0 else " (afterburner needs 100%)"
    if command.speedbrake:
        thrust += "   SPEED BRAKE"
    if command.pitch_override:
        thrust += "   PITCH OVERRIDE"
    alpha = f"alpha {_number(degrees(snapshot.alpha_rad))} deg   {thrust}"
    if on_hud:
        lines = [alpha]
    else:
        knots, feet = mps_to_knots(snapshot.airspeed_mps), metres_to_feet(snapshot.altitude_m)
        lines = [
            f"{_number(knots)} kt true   Mach {_number(snapshot.mach, 2)}   "
            f"{_number(max(feet, 0.0))} ft",
            f"{_number(snapshot.load_factor_g, 1)} g   {alpha}",
        ]
    if command.source is InputSource.KEYBOARD:
        lines.append(_JOYSTICK_NOTES.get(command.stick_status, "steering with the arrow keys"))
    if snapshot.warnings and not snapshot.crashed:
        lines.append("  ".join(sorted(w.value.upper() for w in snapshot.warnings)))
    if snapshot.time_s < _KEY_HELP_S:
        lines.append(_KEY_HELP)
    return "\n".join(lines)


def message_text(frame: ViewFrame) -> str:
    if frame.snapshot.crashed:
        return "YOU HIT THE GROUND\npress R to fly again"
    if frame.paused:
        return "PAUSED\npress P to continue"
    return ""


def shows_stall(frame: ViewFrame) -> bool:
    """The big stall warning gives way to the crash and pause messages."""
    return FlightWarning.STALL in frame.snapshot.warnings and not message_text(frame)


class Messages:
    def __init__(self, base: ShowBase) -> None:
        self._status = OnscreenText(
            parent=base.a2dTopLeft,
            pos=(0.04, -0.07),
            scale=0.045,
            align=TextNode.ALeft,
            fg=(1, 1, 1, 1),
            shadow=(0, 0, 0, 1),
            mayChange=True,
        )
        self._message = OnscreenText(
            pos=(0, 0.04), scale=0.1, fg=(1, 1, 1, 1), bg=(0, 0, 0, 0.7), mayChange=True
        )
        self._stall = OnscreenText(
            "STALL",
            scale=0.12,
            fg=(1, 1, 1, 1),
            bg=(0.75, 0.0, 0.0, 0.85),
            mayChange=True,
        )
        self._stall.hide()
        self._shown = ("", "")

    def update(self, frame: ViewFrame, on_hud: bool) -> None:
        texts = status_text(frame, on_hud), message_text(frame)
        if texts != self._shown:  # laying out text is slow, so only when it changes
            self._shown = texts
            self._status.setText(texts[0])
            self._message.setText(texts[1])
        if shows_stall(frame):
            self._stall.setPos(0, _STALL_HEIGHT[on_hud])
            self._stall.show()
        else:
            self._stall.hide()
