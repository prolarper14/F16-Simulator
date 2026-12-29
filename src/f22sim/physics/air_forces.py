"""Picks the aerodynamic model that belongs to an aircraft's tables."""

from f22sim.contracts import Vector3
from f22sim.physics import aerodynamics, tunnel_aerodynamics
from f22sim.physics.aerodynamics import AeroData, Surfaces
from f22sim.physics.atmosphere import Air
from f22sim.physics.tunnel_aerodynamics import TunnelAeroData


def air_forces(
    data: AeroData | TunnelAeroData,
    air: Air,
    airspeed_mps: float,
    alpha: float,
    beta: float,
    rates_radps: Vector3,
    surfaces: Surfaces,
) -> tuple[Vector3, Vector3]:
    """Body-axis force in newtons and moment in newton metres about the centre of gravity."""
    if isinstance(data, TunnelAeroData):
        mach = airspeed_mps / air.speed_of_sound_mps
        return tunnel_aerodynamics.forces_and_moments(
            data, air.density_kgpm3, airspeed_mps, mach, alpha, beta, rates_radps, surfaces
        )
    return aerodynamics.forces_and_moments(
        data, air.density_kgpm3, airspeed_mps, alpha, beta, rates_radps, surfaces
    )
