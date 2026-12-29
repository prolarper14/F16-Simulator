"""Measures the time per physics step. Not a test, because the result depends on the computer.

Run: uv run python tests/physics/measure_speed.py [folder in config/aircraft]
"""

import sys
import time
from math import sin
from pathlib import Path

from f22sim.contracts import AircraftState, ControlOutputs
from f22sim.physics import create_flight_model

STEPS = 20000
AIRCRAFT = Path(__file__).parents[2] / "config" / "aircraft"


def main() -> None:
    model = create_flight_model(AIRCRAFT / (sys.argv[1] if len(sys.argv) > 1 else "f16"))
    trimmed = model.trim(AircraftState((0, 0, -3000), (200, 0, 0), (1, 0, 0, 0), fuel_kg=2000))
    model.reset(trimmed)
    base = trimmed.controls
    times_ms = []
    for i in range(STEPS):
        if i % 1200 == 0:
            model.reset(trimmed)
        controls = ControlOutputs(
            tail_symmetric_rad=base.tail_symmetric_rad + 0.02 * sin(i / 60),
            aileron_rad=0.05 * sin(i / 45),
            rudder_rad=0.03 * sin(i / 80),
            throttle=base.throttle,
        )
        start = time.perf_counter()
        model.step(controls, 1 / 120)
        times_ms.append((time.perf_counter() - start) * 1000)
    times_ms.sort()
    print(f"{STEPS} steps: median {times_ms[STEPS // 2]:.3f} ms, ", end="")
    print(f"99% below {times_ms[STEPS * 99 // 100]:.3f} ms, worst {times_ms[-1]:.2f} ms")
    print("Target: at most 1.5 ms")


if __name__ == "__main__":
    main()
