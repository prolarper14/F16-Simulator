"""Turns physical keys into named actions."""

from dataclasses import asdict

from f22sim.contracts import KeySettings, KeyState


class KeyTracker:
    def __init__(self, settings: KeySettings) -> None:
        self._action_for_key = {key: action for action, key in asdict(settings).items()}
        self._held: set[str] = set()
        self._pressed: set[str] = set()

    @property
    def keys(self) -> list[str]:
        return list(self._action_for_key)

    def key_down(self, key: str) -> None:
        action = self._action_for_key[key]
        self._held.add(action)
        self._pressed.add(action)

    def key_up(self, key: str) -> None:
        self._held.discard(self._action_for_key[key])

    def release_all(self) -> None:
        self._held.clear()

    def sample(self) -> KeyState:
        """Return the current keys. Each press is reported exactly once."""
        state = KeyState(frozenset(self._held), frozenset(self._pressed))
        self._pressed.clear()
        return state
