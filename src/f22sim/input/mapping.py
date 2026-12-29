"""From stick tilt to command, as in docs/PROJECT_ARCHITECTURE.md, section 7."""

from math import copysign, pi, tau

from f22sim.contracts import JoystickSettings


def wrap_angle(angle_rad: float) -> float:
    """Bring an angle into -180 to 180 degrees, so 179 to -179 counts as 2 degrees."""
    return (angle_rad + pi) % tau - pi


def tilt_to_command(
    angle_rad: float, centre_rad: float, inverted: bool, settings: JoystickSettings
) -> float:
    """Return -1 to 1."""
    # 1. Measure from the centre. Only yaw can really pass 180 degrees.
    tilt_rad = wrap_angle(angle_rad - centre_rad)
    # 2. Inversion.
    if inverted:
        tilt_rad = -tilt_rad
    # 3. Dead zone. Starting from its edge avoids a jump there.
    beyond_rad = max(0.0, abs(tilt_rad) - settings.dead_zone_rad)
    # 4. Scale: maximum tilt gives 1.
    amount = min(1.0, beyond_rad / (settings.max_tilt_rad - settings.dead_zone_rad))
    # 5. Curve: a mix of a straight line and a cube, which is flat near the centre.
    amount = (1.0 - settings.curve) * amount + settings.curve * amount**3
    return copysign(amount, tilt_rad)
