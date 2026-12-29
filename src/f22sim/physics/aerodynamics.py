"""Air forces on the aircraft, built up from a small set of wind-tunnel tables.

This is the simple textbook model of f16_validation. The f16 aircraft has many more
tables; see tunnel_aerodynamics.py.

A coefficient is a force divided by (air pressure from speed x wing area), so the same
table serves every speed and height. Each coefficient is a sum of parts: the shape of
the aircraft at this angle, the deflected surfaces, and the damping caused by rotation.
"""

from dataclasses import dataclass
from math import atan2, cos, sin, sqrt

from f22sim.contracts import Vector3
from f22sim.physics.tables import Axis, blend_rows, lookup

type Rows = tuple[tuple[float, ...], ...]

# Columns of the damping table: force or moment (x y z, l m n) caused by rate (p q r).
DAMPING_COLUMNS = ("cxq", "cyr", "cyp", "czq", "clr", "clp", "cmq", "cnr", "cnp")


@dataclass(frozen=True, slots=True)
class BeyondTables:
    """A rough aircraft for angles of attack the tables do not cover: broadside or backwards.

    Merely holding the edge values would let the aircraft fly steadily backwards. Here the
    air pushes against the direction of motion and turns the nose into the wind.
    """

    blend_rad: float  # angle beyond the edge at which this has fully replaced the tables
    broadside_cz: float  # at 90 degrees
    broadside_cm: float
    tail_first_cx: float  # at 180 degrees
    cn_per_beta_rad: float
    # Rotation damping, which must stay so that tumbling dies away.
    clp: float
    cmq: float
    cnr: float


@dataclass(frozen=True, slots=True)
class AeroData:
    """All tables have one row per angle of attack. Deflections use the contract signs."""

    alpha_rad: Axis
    tail_rad: Axis
    beta_size_rad: Axis  # from 0 up; the aircraft is symmetric, so left mirrors right
    beta_rad: Axis
    cx: Rows  # forward force: alpha x tail
    cm: Rows  # pitching moment: alpha x tail
    cz: tuple[float, ...]  # downward force: alpha
    cl: Rows  # rolling moment: alpha x size of beta
    cn: Rows  # yawing moment: alpha x size of beta
    cl_aileron: Rows  # alpha x beta, per radian of aileron; the next three alike
    cn_aileron: Rows
    cl_rudder: Rows
    cn_rudder: Rows
    damping: Rows  # alpha x DAMPING_COLUMNS
    cz_per_tail_rad: float
    cy_per_beta_rad: float
    cy_per_aileron_rad: float
    cy_per_rudder_rad: float
    wing_area_m2: float
    span_m: float
    chord_m: float
    # How far the centre of gravity lies ahead of the point the tables refer to.
    cg_ahead_m: float
    beyond: BeyondTables


@dataclass(frozen=True, slots=True)
class Surfaces:
    """Actual control angles in radians, contract signs."""

    tail: float = 0.0
    aileron: float = 0.0
    rudder: float = 0.0
    # Ignored by the simple model in this file.
    leading_edge_flap: float = 0.0
    speed_brake: float = 0.0


def flow_angles(velocity_body_mps: Vector3) -> tuple[float, float, float]:
    """Return (airspeed, alpha, beta). Both angles are 0 when standing still."""
    u, v, w = velocity_body_mps
    forward_squared = u * u + w * w
    return (
        sqrt(forward_squared + v * v),
        atan2(w, u),
        atan2(v, sqrt(forward_squared)),
    )


def forces_and_moments(
    data: AeroData,
    density_kgpm3: float,
    airspeed_mps: float,
    alpha: float,
    beta: float,
    rates_radps: Vector3,
    surfaces: Surfaces,
) -> tuple[Vector3, Vector3]:
    """Body-axis force in newtons and moment in newton metres about the centre of gravity."""
    p, q, r = rates_radps
    tail, aileron, rudder = surfaces.tail, surfaces.aileron, surfaces.rudder

    # Beyond the tested sideslip, hold the last value, as the tables do.
    beta_limit = data.beta_size_rad.points[-1]
    beta = max(-beta_limit, min(beta_limit, beta))

    i, f = data.alpha_rad.locate(alpha)
    tail_cell = data.tail_rad.locate(tail)
    size_cell = data.beta_size_rad.locate(abs(beta))
    beta_cell = data.beta_rad.locate(beta)
    side = 1.0 if beta >= 0.0 else -1.0

    cx = lookup(data.cx, i, f, *tail_cell)
    cy = (
        data.cy_per_beta_rad * beta
        + data.cy_per_aileron_rad * aileron
        + data.cy_per_rudder_rad * rudder
    )
    cz = (data.cz[i] + (data.cz[i + 1] - data.cz[i]) * f) * (1.0 - beta * beta)
    cz += data.cz_per_tail_rad * tail
    cl = (
        side * lookup(data.cl, i, f, *size_cell)
        + lookup(data.cl_aileron, i, f, *beta_cell) * aileron
        + lookup(data.cl_rudder, i, f, *beta_cell) * rudder
    )
    cm = lookup(data.cm, i, f, *tail_cell)
    cn = (
        side * lookup(data.cn, i, f, *size_cell)
        + lookup(data.cn_aileron, i, f, *beta_cell) * aileron
        + lookup(data.cn_rudder, i, f, *beta_cell) * rudder
    )

    cxq, cyr, cyp, czq, clr, clp, cmq, cnr, cnp = blend_rows(data.damping, i, f)

    # Everything is replaced, not just added to: otherwise the forces would jump at 180
    # degrees, where the tables' upper and lower edge values meet.
    edges = data.alpha_rad.points
    outside_rad = max(edges[0] - alpha, alpha - edges[-1])
    if outside_rad > 0.0:
        beyond = data.beyond
        weight = min(1.0, outside_rad / beyond.blend_rad)
        cx += weight * (-beyond.tail_first_cx * cos(alpha) - cx)
        cz += weight * (beyond.broadside_cz * sin(alpha) - cz)
        cm += weight * (beyond.broadside_cm * sin(alpha) - cm)
        cl -= weight * cl
        cn += weight * (beyond.cn_per_beta_rad * beta - cn)
        clp += weight * (beyond.clp - clp)
        cmq += weight * (beyond.cmq - cmq)
        cnr += weight * (beyond.cnr - cnr)
        kept = 1.0 - weight
        cxq, cyr, cyp, czq = cxq * kept, cyr * kept, cyp * kept, czq * kept
        clr, cnp = clr * kept, cnp * kept

    # Damping coefficients multiply rate x length / (2 x airspeed). Writing the product
    # with the dynamic pressure out by hand removes the division, so zero speed is safe.
    chord, span = data.chord_m, data.span_m
    steady = 0.5 * density_kgpm3 * airspeed_mps * airspeed_mps * data.wing_area_m2
    turning = 0.25 * density_kgpm3 * airspeed_mps * data.wing_area_m2

    x_n = steady * cx + turning * chord * cxq * q
    y_n = steady * cy + turning * span * (cyr * r + cyp * p)
    z_n = steady * cz + turning * chord * czq * q
    roll_nm = span * (steady * cl + turning * span * (clr * r + clp * p))
    pitch_nm = chord * (steady * cm + turning * chord * cmq * q)
    yaw_nm = span * (steady * cn + turning * span * (cnr * r + cnp * p))

    # The tables' moments are about a fixed point; move them to the centre of gravity.
    ahead = data.cg_ahead_m
    return (x_n, y_n, z_n), (roll_nm, pitch_nm + z_n * ahead, yaw_nm - y_n * ahead)
