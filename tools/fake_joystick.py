"""A simulated joystick that behaves like the Arduino, so no hardware is needed.

It replaces the USB connection inside StickReader, so no COM port is involved:

    fake = FakeJoystick()
    reader = StickReader(fake.open)

See it working:            uv run python tools/stick_monitor.py --fake
Print the raw messages:    uv run python tools/fake_joystick.py
"""

import time
from collections.abc import Callable
from math import sin, tau

from f22sim.input.protocol import format_sample

type Motion = Callable[[float], tuple[float, float, float]]


def slow_circles(time_s: float) -> tuple[float, float, float]:
    """Roll, pitch and yaw in degrees. Starts level, because the first sample is the centre."""
    return (
        30.0 * sin(tau * time_s / 6.0),
        20.0 * sin(tau * time_s / 4.0),
        10.0 * sin(tau * time_s / 10.0),
    )


class FakeJoystick:
    """Change `plugged_in`, `silent`, `imu_failed` or `error` at any time to cause trouble."""

    def __init__(
        self,
        motion: Motion = slow_circles,
        clock: Callable[[], float] = time.perf_counter,
        sleep: Callable[[float], None] = time.sleep,
        rate_hz: float = 100.0,
        calibration_s: float = 1.0,
        damage_every: int = 0,
    ) -> None:
        """`damage_every=50` spoils every 50th line. Tests supply their own clock and sleep."""
        self.name = "fake joystick"
        self.plugged_in = True
        self.silent = False
        self.imu_failed = False
        self.error = ""  # for example "MPU9250 not found"

        self._motion = motion
        self._clock = clock
        self._sleep = sleep
        self._rate_hz = rate_hz
        self._calibration_s = calibration_s
        self._damage_every = damage_every
        self._started_s = clock()
        self._announced = False
        self._samples_made = 0

    def open(self) -> "FakeJoystick":
        """Like opening the USB port, this restarts the 'Arduino'."""
        if not self.plugged_in:
            raise OSError("The fake joystick is unplugged")
        self._started_s = self._clock()
        self._announced = False
        self._samples_made = 0
        return self

    def close(self) -> None:
        pass

    def read(self) -> bytes:
        """Return every line that is due since the last call."""
        self._sleep(0.005)
        if not self.plugged_in:
            raise OSError("The fake joystick was unplugged")
        if self.silent:
            return b""
        if self.error:
            return f"ERROR,{self.error}\r\n".encode("ascii")

        lines = []
        if not self._announced:
            self._announced = True
            lines.append("INFO,Calibrating: keep the stick still")

        running_s = self._clock() - self._started_s - self._calibration_s
        samples_due = int(running_s * self._rate_hz + 1e-6) + 1 if running_s >= 0 else 0
        while self._samples_made < samples_due:
            lines.append(self._make_line(self._samples_made))
            self._samples_made += 1
        return "".join(line + "\r\n" for line in lines).encode("ascii")

    def _make_line(self, number: int) -> str:
        time_s = number / self._rate_hz
        time_ms = round((self._calibration_s + time_s) * 1000)
        flags = 1 if self.imu_failed else 0
        line = format_sample(number % 65536, time_ms, *self._motion(time_s), flags)
        if self._damage_every and number % self._damage_every == self._damage_every - 1:
            line = line[: len(line) // 2]  # cut off, as with a loose cable
        return line


def main() -> None:
    fake = FakeJoystick()
    try:
        while True:
            print(fake.read().decode("ascii"), end="", flush=True)
    except KeyboardInterrupt:
        pass


if __name__ == "__main__":
    main()
