"""Turns uneven drawing time into equal physics steps."""

# Forgives rounding, so that two 1/120 s steps always fit in a 1/60 s frame.
_ROUNDING_S = 1e-9


class FixedStepClock:
    def __init__(self, step_hz: int, max_frame_time_s: float) -> None:
        self.step_s = 1.0 / step_hz
        self._max_frame_time_s = max_frame_time_s
        self._bank_s = 0.0

    def advance(self, frame_dt_s: float) -> int:
        """Bank the frame's time and return how many physics steps are now due."""
        self._bank_s = min(self._bank_s + max(frame_dt_s, 0.0), self._max_frame_time_s)
        steps = int((self._bank_s + _ROUNDING_S) / self.step_s)
        self._bank_s = max(self._bank_s - steps * self.step_s, 0.0)
        return steps

    @property
    def fraction(self) -> float:
        """How far the time left in the bank reaches into the next step, 0 to 1."""
        return min(self._bank_s / self.step_s, 1.0)

    def reset(self) -> None:
        self._bank_s = 0.0
