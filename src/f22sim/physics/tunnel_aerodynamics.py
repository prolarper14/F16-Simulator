"""Air forces on the F-16 from NASA's full set of wind-tunnel tables (TP-1538).

NASA adds up a basic aircraft and the change caused by each control. The basic tables were
measured with the leading-edge flap fully DOWN (25 degrees); the "flap up" tables hold what
changes when it is raised.

NASA's tunnel was slow (about Mach 0.2). MachEffects holds separate corrections for fast
flight. Up to Mach 0.2 they do nothing, so there the result is NASA's.

config/aircraft/f16/AERODYNAMICS.md explains where the numbers come from.
"""

from dataclasses import dataclass
from math import cos, sin

from f22sim.contracts import Vector3
from f22sim.physics.aerodynamics import BeyondTables, Rows, Surfaces
from f22sim.physics.tables import Axis, blend_rows, lookup

# A stack holds several tables with the same inputs: stack[alpha][beta] is a row of
# coefficients. Looking them all up at once is much faster than one at a time.
type Stack = tuple[tuple[tuple[float, ...], ...], ...]

# What the rows of each stack contain. "x_aileron" is the change in CX per radian of aileron.
BASIC = ("x", "y", "z", "l", "m", "n")
PER_RADIAN = ("y_aileron", "l_aileron", "n_aileron", "y_rudder", "l_rudder", "n_rudder")
FLAP_UP = (*BASIC, "y_aileron", "l_aileron", "n_aileron")
FACTORS = (
    "lift_centre_shift",
    "tail",
    "side_force",
    "roll_by_sideslip",
    "yaw_by_sideslip",
    "roll_damping",
    "pitch_damping",
    "yaw_damping",
)


@dataclass(frozen=True, slots=True)
class MachEffects:
    mach: Axis
    alpha_rad: Axis
    cx: Rows  # added: Mach x alpha
    cz: Rows
    factor_mach: Axis
    factors: Rows  # Mach x FACTORS
    control_mach: Axis
    pressure_pa: Axis  # dynamic pressure
    aileron: Rows  # factor: Mach x dynamic pressure
    rudder: Rows


@dataclass(frozen=True, slots=True)
class TunnelAeroData:
    """Deflections use the contract signs. Everything is about the tables' reference point."""

    alpha_rad: Axis
    beta_rad: Axis
    flap_alpha_rad: Axis  # the flap-up tables stop at 45 degrees and then keep their last value
    basic: Stack  # BASIC + PER_RADIAN, tail at 0
    flap_up: Stack  # FLAP_UP
    pitch_tail_rad: Axis
    by_pitch_tail: tuple[Stack, ...]  # per tail angle: change of (x, z, m) since tail 0
    side_tail_rad: Axis
    by_side_tail: tuple[Stack, ...]  # per tail angle: change of (l, n) since tail 0
    tail_moment_factor: tuple[float, ...]  # per pitch_tail_rad
    # alpha x (DAMPING_COLUMNS, speed brake x z m, extra m, extra n and l per radian of beta,
    # speed brake m with the tail fully nose-down, asymmetry y l n)
    by_alpha: Rows
    damping_flap_up: Rows  # flap alpha x DAMPING_COLUMNS
    deep_stall_tail_rad: Axis
    deep_stall_cm: Rows  # alpha x tail
    flap_down_rad: float  # the flap angle of the basic tables
    speed_brake_open_rad: float
    speed_brake_mach: Axis
    speed_brake_drag: Rows  # one column: drag coefficient when fully open
    wing_area_m2: float
    span_m: float
    chord_m: float
    cg_ahead_m: float
    beyond: BeyondTables
    mach_effects: MachEffects


def _blend4(stack: Stack, i: int, f: float, j: int, g: float) -> list[float]:
    """One interpolated row of a stack."""
    d = f * g
    b, c = g - d, f - d
    a = 1.0 - f - b
    left, right = stack[i], stack[i + 1]
    return [
        a * p + b * q + c * r + d * s
        for p, q, r, s in zip(left[j], left[j + 1], right[j], right[j + 1], strict=True)
    ]


def forces_and_moments(
    data: TunnelAeroData,
    density_kgpm3: float,
    airspeed_mps: float,
    mach: float,
    alpha: float,
    beta: float,
    rates_radps: Vector3,
    surfaces: Surfaces,
) -> tuple[Vector3, Vector3]:
    """Body-axis force in newtons and moment in newton metres about the centre of gravity."""
    p, q, r = rates_radps
    tail, aileron, rudder = surfaces.tail, surfaces.aileron, surfaces.rudder
    pressure_pa = 0.5 * density_kgpm3 * airspeed_mps * airspeed_mps

    # Beyond the tested sideslip, hold the last value.
    beta = max(data.beta_rad.points[0], min(data.beta_rad.points[-1], beta))
    i, f = data.alpha_rad.locate(alpha)
    j, g = data.beta_rad.locate(beta)
    flap_i, flap_f = data.flap_alpha_rad.locate(alpha)

    basic = _blend4(data.basic, i, f, j, g)
    cx, cy, cz, cl, cm, cn = basic[:6]
    cy_aileron, cl_aileron, cn_aileron, cy_rudder, cl_rudder, cn_rudder = basic[6:]

    # The leading-edge flap: `up` is 1 when raised, 0 when fully down.
    up = 1.0 - surfaces.leading_edge_flap / data.flap_down_rad
    dx, dy, dz, dl, dm, dn, dy_aileron, dl_aileron, dn_aileron = _blend4(
        data.flap_up, flap_i, flap_f, j, g
    )
    cm_flap_down = cm
    cx, cy, cz = cx + dx * up, cy + dy * up, cz + dz * up
    cl, cm, cn = cl + dl * up, cm + dm * up, cn + dn * up
    cy_aileron += dy_aileron * up
    cl_aileron += dl_aileron * up
    cn_aileron += dn_aileron * up

    # The change caused by turning the tail away from 0.
    k, h = data.pitch_tail_rad.locate(tail)
    x0, z0, m0 = _blend4(data.by_pitch_tail[k], i, f, j, g)
    x1, z1, m1 = _blend4(data.by_pitch_tail[k + 1], i, f, j, g)
    cx_tail, cz_tail, cm_tail = x0 + (x1 - x0) * h, z0 + (z1 - z0) * h, m0 + (m1 - m0) * h
    factors = data.tail_moment_factor
    moment_factor = factors[k] + (factors[k + 1] - factors[k]) * h
    # NASA multiplies the whole moment by this factor, not only the change.
    cm_tail = (cm_flap_down + cm_tail) * moment_factor - cm_flap_down
    k, h = data.side_tail_rad.locate(tail)
    l0, n0 = _blend4(data.by_side_tail[k], i, f, j, g)
    l1, n1 = _blend4(data.by_side_tail[k + 1], i, f, j, g)
    cl += l0 + (l1 - l0) * h
    cn += n0 + (n1 - n0) * h

    cxq, cyr, cyp, czq, clr, clp, cmq, cnr, cnp, x_brake, z_brake, m_brake, *extra = blend_rows(
        data.by_alpha, i, f
    )
    extra_cm, extra_cn_per_beta, extra_cl_per_beta, m_brake_tail_down, *asymmetry = extra
    # The brake opens equally up and down. It turns the nose only by disturbing a turned tail.
    tail_down = tail / data.pitch_tail_rad.points[0]
    m_brake += m_brake_tail_down * max(0.0, min(1.0, tail_down))
    flap = blend_rows(data.damping_flap_up, flap_i, flap_f)
    cxq, cyr, cyp = cxq + flap[0] * up, cyr + flap[1] * up, cyp + flap[2] * up
    czq, clr, clp = czq + flap[3] * up, clr + flap[4] * up, clp + flap[5] * up
    cmq, cnr, cnp = cmq + flap[6] * up, cnr + flap[7] * up, cnp + flap[8] * up
    cl += extra_cl_per_beta * beta
    cn += extra_cn_per_beta * beta

    effects = data.mach_effects
    if mach > effects.mach.points[0]:
        m, w = effects.mach.locate(mach)
        a, b = effects.alpha_rad.locate(alpha)
        cx += lookup(effects.cx, m, w, a, b)
        cz += lookup(effects.cz, m, w, a, b)
        (
            shift,
            tail_factor,
            side_factor,
            roll_factor,
            yaw_factor,
            roll_damping,
            pitch_damping,
            yaw_damping,
        ) = blend_rows(effects.factors, *effects.factor_mach.locate(mach))
        cm += cz * shift  # lift is -cz; moving it back pushes the nose down
        cx_tail, cz_tail, cm_tail = (
            cx_tail * tail_factor,
            cz_tail * tail_factor,
            cm_tail * tail_factor,
        )
        cy, cl, cn = cy * side_factor, cl * roll_factor, cn * yaw_factor
        clp, cmq, cnr = clp * roll_damping, cmq * pitch_damping, cnr * yaw_damping
        control_cell = (
            *effects.control_mach.locate(mach),
            *effects.pressure_pa.locate(pressure_pa),
        )
        aileron *= lookup(effects.aileron, *control_cell)
        rudder *= lookup(effects.rudder, *control_cell)

    brake = surfaces.speed_brake / data.speed_brake_open_rad
    (brake_drag,) = blend_rows(data.speed_brake_drag, *data.speed_brake_mach.locate(mach))
    cx += cx_tail + (x_brake - brake_drag * cos(alpha)) * brake
    cz += cz_tail + (z_brake - brake_drag * sin(alpha)) * brake
    cm += cm_tail + m_brake * brake + extra_cm
    cm += lookup(data.deep_stall_cm, i, f, *data.deep_stall_tail_rad.locate(tail))
    cy += cy_aileron * aileron + cy_rudder * rudder
    cl += cl_aileron * aileron + cl_rudder * rudder
    cn += cn_aileron * aileron + cn_rudder * rudder

    # At high angles of attack the air pushes sideways even without sideslip.
    side_push, roll_push, yaw_push = asymmetry
    cy, cl, cn = cy + side_push, cl + roll_push, cn + yaw_push

    # Beyond the tables: see BeyondTables. Everything is replaced, so that nothing jumps.
    edges = data.alpha_rad.points
    outside_rad = max(edges[0] - alpha, alpha - edges[-1])
    if outside_rad > 0.0:
        beyond = data.beyond
        weight = min(1.0, outside_rad / beyond.blend_rad)
        kept = 1.0 - weight
        cx = cx * kept - weight * beyond.tail_first_cx * cos(alpha)
        cz = cz * kept + weight * beyond.broadside_cz * sin(alpha)
        cm = cm * kept + weight * beyond.broadside_cm * sin(alpha)
        cy -= side_push * weight
        cl *= kept
        cn = cn * kept + weight * beyond.cn_per_beta_rad * beta
        clp = clp * kept + weight * beyond.clp
        cmq = cmq * kept + weight * beyond.cmq
        cnr = cnr * kept + weight * beyond.cnr
        cxq, cyr, cyp, czq = cxq * kept, cyr * kept, cyp * kept, czq * kept
        clr, cnp = clr * kept, cnp * kept

    # Damping coefficients multiply rate x length / (2 x airspeed). Writing the product
    # with the dynamic pressure out by hand removes the division, so zero speed is safe.
    chord, span = data.chord_m, data.span_m
    steady = pressure_pa * data.wing_area_m2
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
