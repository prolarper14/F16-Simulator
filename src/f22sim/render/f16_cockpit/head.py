"""Turns the pilot's head: glances to the sides while keys are held."""

from collections.abc import Set
from math import exp

from f22sim.render.f16_cockpit import layout
from f22sim.render.f16_cockpit.solids import METRES_PER_INCH

_QUICKNESS_PER_S = 11.0  # tuned: a glance is almost finished after half a second
_SETTLED_DEG = 0.01


def glance_deg(held: Set[str], ahead: tuple[float, float]) -> tuple[float, float]:
    """Where the held keys ask the pilot to look: degrees right and up from the nose axis."""
    side = ("look_right" in held) - ("look_left" in held)  # both together cancel out
    down = "look_down" in held
    if "look_back" in held:
        right, up = layout.LOOK_BACK_DEG
        return (-right if side < 0 else right, up)
    if side:
        right, up = layout.LOOK_AT_CONSOLE_DEG if down else layout.LOOK_ASIDE_DEG
        return (side * right, up)
    return layout.LOOK_AT_PANEL_DEG if down else ahead


class Head:
    """Moves like a spring with just enough damping that it never swings past its target."""

    def __init__(self) -> None:
        self.look_at(layout.LOOK_AHEAD_DEG)

    def look_at(self, direction: tuple[float, float]) -> None:
        """Look there at once, and come back there after every glance."""
        self.ahead_deg = direction
        self.look_deg = direction
        self._speed = (0.0, 0.0)

    @property
    def lean_m(self) -> tuple[float, float, float]:
        """How far the head moves right, forward and up to look past the headrest."""
        right = self.look_deg[0]
        start, end = layout.LEAN_BETWEEN_DEG
        part = min(max((abs(right) - start) / (end - start), 0.0), 1.0)
        part = part * part * (3 - 2 * part) * METRES_PER_INCH  # starts and stops gently
        aside, forward, up = layout.LEAN_INCHES
        return (aside * part * (1 if right > 0 else -1), forward * part, up * part)

    def update(self, held: Set[str], dt_s: float) -> None:
        """Uses the spring's exact solution, so the frame rate makes no difference."""
        target = glance_deg(held, self.ahead_deg)
        fade = exp(-_QUICKNESS_PER_S * dt_s)
        look, speeds = [], []
        for now, speed, goal in zip(self.look_deg, self._speed, target, strict=True):
            away = now - goal
            pull = speed + _QUICKNESS_PER_S * away
            look.append(goal + (away + pull * dt_s) * fade)
            speeds.append((speed - _QUICKNESS_PER_S * pull * dt_s) * fade)
        if all(abs(a - b) < _SETTLED_DEG for a, b in zip(look, target, strict=True)) and all(
            abs(speed) < _SETTLED_DEG for speed in speeds
        ):
            look, speeds = target, (0.0, 0.0)
        self.look_deg = tuple(look)
        self._speed = tuple(speeds)
