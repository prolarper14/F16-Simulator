"""Measures how an aircraft performs and compares it with public F-16A figures.

Run: uv run python tests/physics/performance/compare.py [folder in config/aircraft]

Nobody flies here. The aircraft is held still in imaginary moving air, as in a wind tunnel:
set a speed, angle and throttle, take one tiny step and see how the speed starts to change.
That gives lift, drag and thrust, and the rest is arithmetic. It works for any aircraft
folder, because it uses only create_flight_model and the FlightModel contract.

Simplifications: the tail balances the aircraft but its extra lift while turning is left
out, thrust is assumed not to tilt the aircraft, and weight is constant during a manoeuvre.

Every search has limits. A result found at a limit is marked, because the true one may lie
beyond it. The engine tables end at Mach 2, so anything faster is a rough continuation.
"""

import sys
from bisect import bisect_left
from dataclasses import dataclass
from functools import cached_property
from math import cos, degrees, inf, pi, radians, sin, sqrt
from pathlib import Path

from f22sim.contracts import AircraftState, ControlOutputs
from f22sim.contracts.units import STANDARD_GRAVITY_MPS2 as G
from f22sim.contracts.units import feet_to_metres, metres_to_feet, mps_to_knots
from f22sim.physics import create_flight_model

AIRCRAFT = Path(__file__).parents[3] / "config" / "aircraft"
POUND_KG = 0.45359237
TINY_S = 1e-5
ALPHA_LIMIT_DEG = 25  # the F-16 flight computer's limit (NASA TP-1538)
G_LIMIT = 9.0
IDLE, DRY, AFTERBURNER = 0.0, 1.0, 2.0
MACHS = tuple(m / 100 for m in range(20, 301, 5))  # the speeds searched
TOP_FT = 120000  # the heights searched
AT_LIMIT = " (limit of the search)"


def leading_edge_flap_rad(alpha_rad: float, mach: float) -> float:
    """The steady flap angle the real flight computer sets (NASA TP-1538, appendix A).

    Dynamic pressure / static pressure is 0.7 x Mach squared. Aircraft without movable
    leading-edge flaps ignore this.
    """
    angle_deg = 1.38 * degrees(alpha_rad) - 9.05 * 0.7 * mach * mach + 1.45
    return radians(max(0.0, min(25.0, angle_deg)))


@dataclass(frozen=True)
class Polar:
    """Lift and drag in newtons at one height and speed, tail balanced, at rising lift."""

    lift_n: tuple[float, ...]
    drag_n: tuple[float, ...]
    alpha_rad: tuple[float, ...]

    def at_lift(self, wanted_n: float) -> tuple[float, float] | None:
        """(drag, alpha), or None if the wing cannot lift this much."""
        if not self.lift_n or not self.lift_n[0] <= wanted_n <= self.lift_n[-1]:
            return None
        i = max(1, bisect_left(self.lift_n, wanted_n))
        share = (wanted_n - self.lift_n[i - 1]) / (self.lift_n[i] - self.lift_n[i - 1])
        return tuple(
            row[i - 1] + (row[i] - row[i - 1]) * share for row in (self.drag_n, self.alpha_rad)
        )


@dataclass(frozen=True)
class TopSpeed:
    """Mach numbers in level flight, None if there is none.

    They differ if drag peaks near the speed of sound: an aircraft may be able to stay
    fast beyond the peak, for example after a dive, without having the thrust to cross it.
    """

    reachable: float | None  # by speeding up from level flight below the speed of sound
    held: float | None  # the fastest at which thrust still equals drag


class Tunnel:
    """One aircraft, held at any height (feet) and Mach number."""

    def __init__(self, folder: Path) -> None:
        self.model = create_flight_model(folder)
        self._polars: dict[tuple[float, float], Polar] = {}
        self._thrusts: dict[tuple[float, float, float], tuple[float, float]] = {}
        self._sound: dict[float, float] = {}

    def _probe(self, altitude_m, speed_mps, alpha, fuel_kg, power=0.0, tail=0.0, flap=0.0):
        """(forward, downward, pitching) acceleration without gravity, and fuel flow in kg/s."""
        throttle = min(power, 1.0)
        controls = ControlOutputs(
            tail_symmetric_rad=tail,
            leading_edge_flap_rad=flap,
            throttle=(throttle, throttle),
            afterburner=power > 1.0,
        )
        velocity = (speed_mps * cos(alpha), 0.0, speed_mps * sin(alpha))
        self.model.reset(
            AircraftState(
                (0.0, 0.0, -altitude_m),
                velocity,
                (1.0, 0.0, 0.0, 0.0),
                fuel_kg=fuel_kg,
                engine_power=(power, power),
                controls=controls,
            )
        )
        after = self.model.step(controls, TINY_S).state
        return (
            (after.velocity_body_mps[0] - velocity[0]) / TINY_S,
            (after.velocity_body_mps[2] - velocity[2]) / TINY_S - G,
            after.rates_body_radps[1] / TINY_S,
            (fuel_kg - after.fuel_kg) / TINY_S,
        )

    @cached_property
    def dry_mass_kg(self) -> float:
        """Mass without fuel, found by weighing: the same push moves a lighter aircraft faster."""
        light, heavy = 500.0, 2500.0
        fast, slow = (self._probe(0.0, 0.0, 0.0, fuel, DRY)[0] for fuel in (light, heavy))
        return (slow * heavy - fast * light) / (fast - slow)

    @cached_property
    def tail_limit_rad(self) -> float:
        self._probe(0.0, 0.0, 0.0, 0.0)
        after = self.model.step(ControlOutputs(tail_symmetric_rad=pi / 2), 5.0)
        return after.state.controls.tail_symmetric_rad

    def speed_of_sound(self, altitude_ft: float) -> float:
        if altitude_ft not in self._sound:
            state = AircraftState(
                (0.0, 0.0, -feet_to_metres(altitude_ft)), (100.0, 0.0, 0.0), (1.0, 0.0, 0.0, 0.0)
            )
            self._sound[altitude_ft] = 100.0 / self.model.reset(state).mach
        return self._sound[altitude_ft]

    def polar(self, altitude_ft: float, mach: float) -> Polar:
        key = altitude_ft, round(mach, 4)
        if key not in self._polars:
            self._polars[key] = self._measure_polar(altitude_ft, mach)
        return self._polars[key]

    def _measure_polar(self, altitude_ft: float, mach: float) -> Polar:
        height, speed = feet_to_metres(altitude_ft), mach * self.speed_of_sound(altitude_ft)
        points = []
        for alpha_deg in range(-4, ALPHA_LIMIT_DEG + 1):
            alpha = radians(alpha_deg)
            flap = leading_edge_flap_rad(alpha, mach)

            def pitching(tail, alpha=alpha, flap=flap):
                return self._probe(height, speed, alpha, 0.0, tail=tail, flap=flap)[2]

            tail = _root(pitching, -self.tail_limit_rad, self.tail_limit_rad)
            if tail is None:
                continue
            forward, down, _, _ = self._probe(height, speed, alpha, 0.0, tail=tail, flap=flap)
            lift = self.dry_mass_kg * (forward * sin(alpha) - down * cos(alpha))
            drag = -self.dry_mass_kg * (forward * cos(alpha) + down * sin(alpha))
            if points and lift <= points[-1][0]:
                if alpha_deg > 5:
                    break  # stalled: more angle gives no more lift
                points.clear()
            points.append((lift, drag, alpha))
        return Polar(*zip(*points, strict=True)) if points else Polar((), (), ())

    def thrust(self, altitude_ft: float, mach: float, power: float) -> tuple[float, float]:
        """Newtons, and fuel flow in kg/s."""
        key = altitude_ft, round(mach, 4), power
        if key not in self._thrusts:
            height, speed = feet_to_metres(altitude_ft), mach * self.speed_of_sound(altitude_ft)
            fuel = 1000.0
            on = self._probe(height, speed, 0.0, fuel, power)
            off = self._probe(height, speed, 0.0, 0.0)
            newtons = on[0] * (self.dry_mass_kg + fuel) - off[0] * self.dry_mass_kg
            self._thrusts[key] = newtons, on[3]
        return self._thrusts[key]

    # --- Performance. All use the weight in kilograms and the load factor in g. ---

    def spare_force(self, altitude_ft, mach, mass_kg, power, load_g=1.0) -> float:
        """Thrust minus drag in newtons, or minus infinity where the wing cannot lift this."""
        thrust, _ = self.thrust(altitude_ft, mach, power)
        lift = load_g * mass_kg * G
        for _ in range(3):  # thrust points along the nose, so it carries a little of the weight
            found = self.polar(altitude_ft, mach).at_lift(lift)
            if found is None:
                return -inf
            drag, alpha = found
            lift = load_g * mass_kg * G - thrust * sin(alpha)
        return thrust * cos(alpha) - drag

    def climb_mps(self, altitude_ft, mach, mass_kg, power) -> float:
        speed = mach * self.speed_of_sound(altitude_ft)
        return self.spare_force(altitude_ft, mach, mass_kg, power) * speed / (mass_kg * G)

    def best_climb(self, altitude_ft, mass_kg, power, machs=MACHS) -> tuple[float, float]:
        """(climb rate, Mach)."""
        return max((self.climb_mps(altitude_ft, mach, mass_kg, power), mach) for mach in machs)

    def top_speed(self, altitude_ft, mass_kg, power) -> TopSpeed:
        def possible(mach):
            return self.spare_force(altitude_ft, mach, mass_kg, power) >= 0.0

        flags = [possible(mach) for mach in MACHS]

        def end_of_run(i):
            """The highest speed that can be reached from speed number i without a gap."""
            while i + 1 < len(MACHS) and flags[i + 1]:
                i += 1
            return MACHS[i] if i + 1 == len(MACHS) else _edge(possible, MACHS[i], MACHS[i + 1])

        level = [i for i, flag in enumerate(flags) if flag]
        subsonic = [i for i in level if MACHS[i] < 1.0]
        return TopSpeed(
            end_of_run(subsonic[-1]) if subsonic else None,
            end_of_run(level[-1]) if level else None,
        )

    def minimum_speed_mps(self, altitude_ft, mass_kg) -> float | None:
        """None if the wing cannot carry this weight below the speed of sound."""

        def too_slow(mach):
            return self.spare_force(altitude_ft, mach, mass_kg, IDLE) == -inf

        for mach in (m / 100 for m in range(5, 100, 5)):
            if not too_slow(mach):
                slowest = _edge(too_slow, mach - 0.05, mach)
                return slowest * self.speed_of_sound(altitude_ft)
        return None

    def service_ceiling_ft(self, mass_kg, power, machs=MACHS) -> float | None:
        """Where the best steady climb has fallen to 100 feet per minute, the usual definition.

        TOP_FT if it still climbs there, None if it cannot even climb at sea level.
        """

        def climbs(altitude_ft):
            best, _ = self.best_climb(altitude_ft, mass_kg, power, machs)
            return best >= feet_to_metres(100) / 60

        if not climbs(0):
            return None
        return TOP_FT if climbs(TOP_FT) else _edge(climbs, 0, TOP_FT, 100)

    def load_factor_g(self, altitude_ft, mach, mass_kg, power, sustained) -> float:
        def possible(load_g):
            spare = self.spare_force(altitude_ft, mach, mass_kg, power, load_g)
            return spare >= 0.0 if sustained else spare > -inf

        if not possible(1.0):
            return 0.0
        return G_LIMIT if possible(G_LIMIT) else _edge(possible, 1.0, G_LIMIT)

    def turn_degps(self, altitude_ft, mach, mass_kg, power, sustained=True) -> float:
        load = self.load_factor_g(altitude_ft, mach, mass_kg, power, sustained)
        speed = mach * self.speed_of_sound(altitude_ft)
        return degrees(G * sqrt(max(load * load - 1.0, 0.0)) / speed)

    def acceleration_mps2(self, altitude_ft, mach, mass_kg, power) -> float:
        return self.spare_force(altitude_ft, mach, mass_kg, power) / mass_kg

    def seconds_to_accelerate(self, altitude_ft, start, end, mass_kg, power) -> float:
        steps = 14
        width, total = (end - start) / steps, 0.0
        for i in range(steps):
            rate = self.acceleration_mps2(altitude_ft, start + (i + 0.5) * width, mass_kg, power)
            if rate <= 0.0:
                return inf
            total += width * self.speed_of_sound(altitude_ft) / rate
        return total

    def cruise_flow_kgps(self, altitude_ft, mach, mass_kg) -> float | None:
        """Fuel flow in steady level flight without afterburner."""
        if self.spare_force(altitude_ft, mach, mass_kg, DRY) < 0.0:
            return None
        power = _edge(
            lambda p: self.spare_force(altitude_ft, mach, mass_kg, p) < 0.0, IDLE, DRY, 1e-3
        )
        return self.thrust(altitude_ft, mach, power)[1]

    def glide(self, altitude_ft, mass_kg, machs) -> tuple[float, float]:
        """(metres forward per metre lost, Mach), with a dead engine."""
        best = (0.0, 0.0)
        for mach in machs:
            found = self.polar(altitude_ft, mach).at_lift(mass_kg * G)
            if found:
                best = max(best, (mass_kg * G / found[0], mach))
        return best


def _root(function, low, high):
    """Where a steadily changing function crosses zero (regula falsi), or None."""
    at_low, at_high = function(low), function(high)
    if at_low * at_high > 0.0:
        return None
    for _ in range(40):
        middle = high - at_high * (high - low) / (at_high - at_low)
        value = function(middle)
        if abs(value) < 1e-5:
            return middle
        if value * at_high < 0.0:
            low, at_low = high, at_high
        else:
            at_low *= 0.5
        high, at_high = middle, value
    return high


def _edge(true_at, inside, outside, precision=1e-3):
    """The border between a place where true_at holds and one where it does not."""
    while abs(outside - inside) > precision:
        middle = 0.5 * (inside + outside)
        if true_at(middle):
            inside = middle
        else:
            outside = middle
    return 0.5 * (inside + outside)


def _mach(value) -> str:
    if value is None:
        return "cannot"
    return f"{value:.2f}" + (AT_LIMIT if value == MACHS[-1] else "")


def _at_mach(value: str, mach: float, machs=MACHS) -> str:
    """A best value and its Mach number, marked if a wider search might find a better one."""
    return f"{value} at Mach {mach:.2f}" + (AT_LIMIT if mach in (machs[0], machs[-1]) else "")


def report(folder: Path) -> list[tuple[str, str, str, str]]:
    """Rows of (what and at which weight, ours, public figure, source of the public figure)."""
    aircraft = Tunnel(folder)
    empty = aircraft.dry_mass_kg
    combat = 20500 * POUND_KG  # NASA TP-1538
    nasa = 20048 * POUND_KG  # NASA CR, "generic F-16A" simulation
    full_fuel = 6970 * POUND_KG  # aerospaceweb.org
    rows = []

    def add(what, ours, public="none found", source=""):
        rows.append((what, ours, public, source))

    add("Weight without fuel, lb", f"{empty / POUND_KG:.0f}", "15 586 empty", "ELEGANCE")
    for name, power, sea, high, source in (
        ("afterburner", AFTERBURNER, "1.2", "2.02; 2.05", "SP468; WEB"),
        ("dry", DRY, "none found", "none found", ""),
    ):
        for altitude, place, public, origin in (
            (0, "sea level", sea, source and "WEB"),
            (40000, "40 000 ft", high, source),
        ):
            top = aircraft.top_speed(altitude, combat, power)
            what = f"Top Mach, {place}, {name}, 20 500 lb"
            add(f"{what}, reached in level flight", _mach(top.reachable), public, origin)
            add(f"{what}, held once there", _mach(top.held), public, origin)
    for name, power, public in (("afterburner", AFTERBURNER, "50 000"), ("dry", DRY, "none found")):
        climb, mach = aircraft.best_climb(0, combat, power)
        add(
            f"Best climb, sea level, {name}, 20 500 lb, ft/min",
            _at_mach(f"{metres_to_feet(climb) * 60:.0f}", mach),
            public,
            "WEB" if power == AFTERBURNER else "",
        )
    for mach, public in ((0.6, "13.9"), (0.7, "14.9"), (0.8, "15.6")):
        rate = mps_to_knots(aircraft.acceleration_mps2(15000, mach, nasa, AFTERBURNER))
        what = f"Acceleration, Mach {mach}, 15 000 ft, afterburner, 20 048 lb, knots/s"
        add(what, f"{rate:.1f}", public, "CR94 fig 6.16b")
    seconds = aircraft.seconds_to_accelerate(30000, 0.9, 1.6, combat, AFTERBURNER)
    add("Mach 0.9 to 1.6, 30 000 ft, afterburner, 20 500 lb, s", f"{seconds:.0f}")
    fast = max((aircraft.turn_degps(15000, m, nasa, AFTERBURNER, False), m) for m in MACHS)
    add(
        "Fastest turn while slowing, 15 000 ft, 20 048 lb, deg/s",
        _at_mach(f"{fast[0]:.1f}", fast[1]),
        "about 19.4 at 0.6-0.7",
        "CR94 fig 6.16a",
    )
    for altitude in (0, 15000):
        held = max((aircraft.turn_degps(altitude, m, combat, AFTERBURNER), m) for m in MACHS)
        add(
            f"Fastest turn without slowing, {altitude} ft, 20 500 lb, deg/s",
            _at_mach(f"{held[0]:.1f}", held[1]),
        )
    load = aircraft.load_factor_g(30000, 0.9, combat, AFTERBURNER, True)
    add(
        "Load held at Mach 0.9, 30 000 ft, 20 500 lb, g",
        f"{load:.1f}" + (AT_LIMIT if load == G_LIMIT else ""),
    )
    speed = aircraft.minimum_speed_mps(0, combat)
    knots = "cannot" if speed is None else f"{mps_to_knots(speed):.0f}"
    add("Slowest level speed, sea level, 25 deg alpha, 20 500 lb, knots", knots)
    ceiling = aircraft.service_ceiling_ft(combat, AFTERBURNER)
    if ceiling is None:
        height = "cannot"
    elif ceiling == TOP_FT:
        height = f"{ceiling}{AT_LIMIT}"
    else:
        _, mach = aircraft.best_climb(ceiling, combat, AFTERBURNER)
        height = _at_mach(f"{ceiling:.0f}", mach)
    add("Service ceiling, afterburner, 20 500 lb, ft", height, "50 000 or more", "WEB")
    ratio, mach = aircraft.glide(20000, empty, MACHS)
    add("Glide ratio, 20 000 ft, no fuel", _at_mach(f"{ratio:.1f}", mach))

    middle = empty + 0.5 * full_fuel  # average weight while burning a full tank
    flows = [(aircraft.cruise_flow_kgps(30000, m, middle), m) for m in MACHS]
    flows = [(flow, m) for flow, m in flows if flow]
    if flows:
        flow, mach = min(flows)
        hours = full_fuel / flow / 3600
        add("Longest time on full internal fuel, 30 000 ft, h", _at_mach(f"{hours:.1f}", mach))
        reach, mach = max(
            (m * aircraft.speed_of_sound(30000) * full_fuel / flow / 1852, m) for flow, m in flows
        )
        add(
            "Range on full internal fuel, 30 000 ft, nautical miles",
            _at_mach(f"{reach:.0f}", mach),
            "2 200 with extra tanks",
            "SP468",
        )
    _, flow = aircraft.thrust(0, 0.9, AFTERBURNER)
    add(
        "Full internal fuel in afterburner, sea level, Mach 0.9, min",
        f"{full_fuel / flow / 60:.1f}",
    )
    return rows


def main() -> None:
    folder = AIRCRAFT / (sys.argv[1] if len(sys.argv) > 1 else "f16")
    print(f"| {folder.name} | Ours | Public | Source |\n|---|---|---|---|")
    for row in report(folder):
        print("| " + " | ".join(row) + " |")


if __name__ == "__main__":
    main()
