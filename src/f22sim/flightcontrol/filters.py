"""The small building blocks that control diagrams are drawn with.

Diagrams describe filters with `s`, meaning "rate of change". Each class here is one such
box, turned into steps that are stable for any step length: the input is taken to move in a
straight line between two steps.
"""

from bisect import bisect_right
from math import exp


class FirstOrder:
    """The box (lead s + gain) / (s + pole).

    lead 0 and gain = pole is a smoothing filter; gain 0 passes only changes ("washout").
    """

    def __init__(self, lead: float, gain: float, pole: float) -> None:
        self._lead = lead
        self._share = gain / pole - lead
        self._pole = pole
        self._dt_s = -1.0
        self._keep = 1.0
        self.settle(0.0)

    def settle(self, value: float) -> float:
        """Act as if the input had always been `value`."""
        self._input = self._slow = value
        return (self._share + self._lead) * value

    def update(self, value: float, dt_s: float) -> float:
        if dt_s != self._dt_s:
            self._dt_s = dt_s
            self._keep = exp(-self._pole * dt_s)
        middle = 0.5 * (self._input + value)
        self._slow = middle + (self._slow - middle) * self._keep
        self._input = value
        return self._share * self._slow + self._lead * value


class SecondOrder:
    """The box (a2 s^2 + a1 s + a0) / (s^2 + b1 s + b0), stepped with the trapezium rule."""

    def __init__(self, top: tuple[float, float, float], bottom: tuple[float, float]) -> None:
        a2, a1, a0 = top
        self._b1, self._b0 = bottom
        self._direct = a2
        self._from_position = a0 - a2 * self._b0
        self._from_speed = a1 - a2 * self._b1
        self.settle(0.0)

    def settle(self, value: float) -> float:
        self._input = value
        self._position, self._speed = value / self._b0, 0.0
        return self._output(value)

    def update(self, value: float, dt_s: float) -> float:
        half = 0.5 * dt_s
        push = half * (self._input + value)
        x, v = self._position, self._speed
        # Solve new = old + dt x average(rate now, rate afterwards) for both numbers.
        known = v + push - half * (self._b1 * v + self._b0 * (2.0 * x + half * v))
        self._speed = known / (1.0 + half * (self._b1 + half * self._b0))
        self._position = x + half * (v + self._speed)
        self._input = value
        return self._output(value)

    def _output(self, value: float) -> float:
        return (
            self._from_position * self._position
            + self._from_speed * self._speed
            + self._direct * value
        )


class Schedule:
    """A graph made of straight lines. Beyond its ends the last value is held."""

    def __init__(self, points: tuple[tuple[float, float], ...]) -> None:
        self._x = tuple(x for x, _ in points)
        self._y = tuple(y for _, y in points)

    def __call__(self, x: float) -> float:
        xs, ys = self._x, self._y
        if x <= xs[0]:
            return ys[0]
        if x >= xs[-1]:
            return ys[-1]
        i = bisect_right(xs, x)
        return ys[i - 1] + (ys[i] - ys[i - 1]) * (x - xs[i - 1]) / (xs[i] - xs[i - 1])


def clamp(value: float, low: float, high: float) -> float:
    return low if value < low else high if value > high else value
