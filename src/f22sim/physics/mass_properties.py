"""How the weight of the fuel changes the aircraft's resistance to turning.

A full tank makes the aircraft harder to roll, pitch and yaw. NASA published the inertia
at one weight; fuel more or less than at that weight is added or taken away here.
"""

from dataclasses import dataclass

from f22sim.contracts import ConfigError
from f22sim.physics.rigid_body import Inertia


@dataclass(frozen=True, slots=True)
class FuelLoad:
    capacity_kg: float
    reference_kg: float  # on board when the published inertia applies
    # Average squared distance of the fuel from each axis, so inertia per kg of fuel, in m2.
    roll_m2: float
    pitch_m2: float
    yaw_m2: float

    def inertia(self, reference: Inertia, fuel_kg: float) -> Inertia:
        extra_kg = max(fuel_kg, 0.0) - self.reference_kg
        return Inertia(
            reference.xx_kgm2 + extra_kg * self.roll_m2,
            reference.yy_kgm2 + extra_kg * self.pitch_m2,
            reference.zz_kgm2 + extra_kg * self.yaw_m2,
            reference.xz_kgm2,
        )


def _is_possible(inertia: Inertia) -> bool:
    """True if some solid object could have this inertia."""
    axes = inertia.xx_kgm2, inertia.yy_kgm2, inertia.zz_kgm2
    return (
        min(axes) > 0.0
        and 2.0 * max(axes) <= sum(axes)  # no axis can exceed the other two together
        and inertia.xz_kgm2**2 < inertia.xx_kgm2 * inertia.zz_kgm2
    )


def load_weights(file, reference: Inertia) -> tuple[float, FuelLoad]:
    """(mass without fuel in kg, fuel load), from the opened aircraft.toml of aircraft_data.

    `reference` is the inertia at mass.inertia_weight_lb.
    """
    empty_kg = file.value("mass", "empty_lb", 100, 1e6)
    load_kg = file.value("mass", "pilot_and_load_lb", 0, 1e6)
    without_fuel_kg = empty_kg + load_kg
    fuel = FuelLoad(
        capacity_kg=file.value("mass", "fuel_capacity_lb", 0, 1e6),
        reference_kg=file.value("mass", "inertia_weight_lb", 100, 1e6) - without_fuel_kg,
        roll_m2=file.value("mass", "fuel_roll_radius_ft", 0, 100) ** 2,
        pitch_m2=file.value("mass", "fuel_pitch_radius_ft", 0, 100) ** 2,
        yaw_m2=file.value("mass", "fuel_yaw_radius_ft", 0, 100) ** 2,
    )
    if not 0.0 <= fuel.reference_kg <= fuel.capacity_kg:
        raise ConfigError(
            f"{file.path}: mass.inertia_weight_lb must lie between the weight without fuel and "
            "the weight with full tanks"
        )
    # Inertia changes in a straight line with fuel, so if both ends are possible, all are.
    for name, fuel_kg in (("empty", 0.0), ("full", fuel.capacity_kg)):
        if not _is_possible(fuel.inertia(reference, fuel_kg)):
            raise ConfigError(
                f"{file.path}: with {name} tanks no real object could have the resulting "
                "inertia. Check mass.fuel_roll_radius_ft, mass.fuel_pitch_radius_ft, "
                "mass.fuel_yaw_radius_ft and [inertia]"
            )
    return without_fuel_kg, fuel
