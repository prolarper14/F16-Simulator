"""The F-16's flight control system, following the diagrams in NASA TP-1538, appendix A.

Inside, everything uses NASA's units and signs so that the code can be read next to the
diagrams: degrees, g, and surface angles whose positive direction pushes the nose DOWN, the
RIGHT wing up, and the nose LEFT. `_to_contract` and `_Sensors` are the only places that
convert, so a sign mistake has only two places to hide.
"""

from dataclasses import replace
from math import cos, degrees, isfinite, radians
from typing import NamedTuple

from f22sim.contracts import ControlOutputs, PilotCommand, SimSnapshot
from f22sim.flightcontrol.filters import FirstOrder, SecondOrder, clamp
from f22sim.flightcontrol.gains import Gains

# Dynamic pressure / static pressure = (ratio of specific heats / 2) x Mach^2.
# 1.4 is the standard value for air.
_PRESSURE_RATIO_PER_MACH2 = 0.7

# What a snapshot says when physics does not (yet) simulate accelerometers.
_NO_ACCELEROMETER = (0.0, 0.0, -1.0)


class _Sensors(NamedTuple):
    """What the control system can measure, in the units and signs of the diagrams."""

    alpha_deg: float
    p_degps: float
    q_degps: float
    r_degps: float
    normal_g: float  # up through the cockpit roof; cos(alpha) in level flight
    side_g: float  # to the right
    pressure_kpa: float
    pressure_ratio: float
    tail_deg: float  # actual angle, nose down positive

    @classmethod
    def read(cls, snapshot: SimSnapshot) -> "_Sensors":
        p, q, r = snapshot.state.rates_body_radps
        accelerometer = snapshot.accelerometer_body_g
        if accelerometer == _NO_ACCELEROMETER:
            # Close to the real reading unless thrust and drag are far out of balance.
            # Harmless when a real accelerometer reads exactly this, parked and level.
            normal_g, side_g = snapshot.load_factor_g * cos(snapshot.alpha_rad), 0.0
        else:
            normal_g, side_g = -accelerometer[2], accelerometer[1]
        return cls(
            alpha_deg=degrees(snapshot.alpha_rad),
            p_degps=degrees(p),
            q_degps=degrees(q),
            r_degps=degrees(r),
            normal_g=normal_g,
            side_g=side_g,
            pressure_kpa=snapshot.dynamic_pressure_pa / 1000.0,
            pressure_ratio=_PRESSURE_RATIO_PER_MACH2 * snapshot.mach**2,
            tail_deg=-degrees(snapshot.state.controls.tail_symmetric_rad),
        )


class F16FlightController:
    """Turns stick movements into surface angles, once per physics step."""

    def __init__(self, gains: Gains) -> None:
        self._gains = gains
        self._pitch = _PitchAxis(gains)
        self._roll = _RollAxis(gains)
        self._yaw = _YawAxis(gains)
        flap = gains.leading_edge_flap
        self._flap_lead = FirstOrder(flap.lead_ratio, flap.lead_pole_per_s, flap.lead_pole_per_s)
        self._started = False

    def reset(self) -> None:
        self._started = False

    def update(self, command: PilotCommand, snapshot: SimSnapshot, dt_s: float) -> ControlOutputs:
        sensors = _Sensors.read(snapshot)
        command = _without_broken_numbers(command)
        if not self._started:
            self._settle(sensors)
            self._started = True

        alpha_deg = self._pitch.filter_alpha(sensors, dt_s)
        yaw_rate_degps = self._yaw.filter_yaw_rate(sensors, dt_s)
        tail_deg = self._pitch.update(
            command.pitch, command.pitch_override, alpha_deg, sensors, dt_s
        )
        aileron_deg = self._roll.update(
            command.roll, alpha_deg, yaw_rate_degps, tail_deg, sensors, dt_s
        )
        rudder_deg = self._yaw.update(
            command.yaw, alpha_deg, yaw_rate_degps, aileron_deg, sensors, dt_s
        )
        return self._to_contract(
            tail_deg, aileron_deg, rudder_deg, self._flap(sensors, dt_s), command
        )

    def _settle(self, sensors: _Sensors) -> None:
        """Start every filter as if the aircraft had always been flying like this.

        This keeps the surfaces where the trimmed start put them, so there is no jolt.
        """
        self._pitch.settle(sensors)
        self._roll.settle(sensors)
        self._yaw.settle(sensors)
        self._flap_lead.settle(sensors.alpha_deg)

    def _flap(self, sensors: _Sensors, dt_s: float) -> float:
        """Droop the wing's front edge as alpha rises, less so at high speed."""
        gains = self._gains.leading_edge_flap
        angle_deg = (
            gains.per_alpha * self._flap_lead.update(sensors.alpha_deg, dt_s)
            + gains.per_pressure_ratio * sensors.pressure_ratio
            + gains.offset_deg
        )
        return clamp(angle_deg, gains.min_deg, gains.max_deg)

    def _to_contract(
        self,
        tail_deg: float,
        aileron_deg: float,
        rudder_deg: float,
        flap_deg: float,
        command: PilotCommand,
    ) -> ControlOutputs:
        """The contract wants radians, and positive to mean nose up, right wing down, nose right."""
        differential_deg = self._gains.roll.differential_tail_per_aileron * aileron_deg
        return ControlOutputs(
            tail_symmetric_rad=-radians(tail_deg),
            tail_differential_rad=-radians(differential_deg),
            aileron_rad=-radians(aileron_deg),
            rudder_rad=-radians(rudder_deg),
            leading_edge_flap_rad=radians(flap_deg),
            speedbrake_rad=radians(self._gains.speed_brake.open_deg) if command.speedbrake else 0.0,
            throttle=(command.throttle, command.throttle),
            afterburner=command.afterburner,
        )


class _PitchAxis:
    """Figure 62: the stick asks for g; alpha feedback adds stability and limits.

    Figure 28: fast rolling is treated as extra alpha, so the nose is held down early.
    """

    def __init__(self, gains: Gains) -> None:
        pitch, limit = gains.pitch, gains.roll_rate_limit
        self._gains = pitch
        self._limit = limit
        self._override = gains.pitch_override
        self._gradient = gains.stick.pitch_command_g
        self._stick = _smoothing(gains.stick.smoothing_per_s)
        self._command = _smoothing(pitch.command_smoothing_per_s)
        self._alpha = _smoothing(pitch.alpha_smoothing_per_s)
        self._washout = FirstOrder(1.0, 0.0, pitch.washout_per_s)
        self._normal_g = _smoothing(pitch.g_smoothing_per_s)
        self._lead = FirstOrder(pitch.lead_ratio, pitch.lead_pole_per_s, pitch.lead_pole_per_s)
        self._rolling = _smoothing(limit.pseudo_alpha_smoothing_per_s)
        self._integral_deg = 0.0
        self._override_share = 0.0

    def settle(self, sensors: _Sensors) -> None:
        gains = self._gains
        self._override_share = 0.0
        alpha_deg = self._alpha.settle(self._limited_alpha(sensors))
        pseudo_deg = self._pseudo_alpha(self._rolling.settle(abs(sensors.p_degps)))
        trim_g = self._steady_g(alpha_deg)
        self._stick.settle(0.0)
        self._command.settle(trim_g)
        self._washout.settle(sensors.q_degps)
        increment_g = self._normal_g.settle(sensors.normal_g - 1.0)
        soft, hard = self._alpha_limiter(alpha_deg + pseudo_deg, 0.0, sensors)
        error = self._loop_gain(sensors) * (self._lead.settle(increment_g + soft) + hard - trim_g)
        # Choose the integral so that the first request equals the present tail angle.
        limit = gains.integral_limit_deg
        self._integral_deg = clamp(
            sensors.tail_deg - gains.tail_per_alpha * alpha_deg - error, -limit, limit
        )

    def filter_alpha(self, sensors: _Sensors, dt_s: float) -> float:
        return self._alpha.update(self._limited_alpha(sensors), dt_s)

    def update(
        self, stick: float, override: bool, alpha_deg: float, sensors: _Sensors, dt_s: float
    ) -> float:
        """Return the tail angle, nose down positive."""
        gains = self._gains
        stick = self._stick.update(clamp(stick, -1.0, 1.0), dt_s)
        wanted_g = clamp(
            self._gradient(stick) + self._steady_g(alpha_deg),
            gains.min_increment_g_by_kpa(sensors.pressure_kpa),
            gains.max_increment_g,
        )
        wanted_g = self._command.update(wanted_g, dt_s)

        turning_degps = self._washout.update(sensors.q_degps, dt_s)
        pseudo_deg = self._pseudo_alpha(self._rolling.update(abs(sensors.p_degps), dt_s))
        soft, hard = self._alpha_limiter(alpha_deg + pseudo_deg, turning_degps, sensors)
        measured_g = (
            self._normal_g.update(sensors.normal_g - 1.0, dt_s)
            + gains.rate_g_per_degps * turning_degps
            + soft
        )
        error_deg = self._loop_gain(sensors) * (
            self._lead.update(measured_g, dt_s) + hard - wanted_g
        )
        stability_deg = gains.tail_per_alpha * alpha_deg
        self._integrate(error_deg, stability_deg, dt_s)
        tail_deg = error_deg + self._integral_deg + stability_deg
        tail_deg = clamp(tail_deg, -gains.tail_limit_deg, gains.tail_limit_deg)
        return self._overridden(tail_deg, stick, override, sensors, dt_s)

    def _overridden(
        self, tail_deg: float, stick: float, held: bool, sensors: _Sensors, dt_s: float
    ) -> float:
        """The "pitch rocker" of page 27: the stick moves the tail directly, without limiter.

        Only far beyond the stall, so that a careless press cannot overload the aircraft. The
        change from one law to the other is faded, so the tail never jumps.
        """
        gains = self._override
        active = held and abs(sensors.alpha_deg) >= gains.alpha_deg
        step = dt_s / gains.fade_s
        self._override_share = clamp(self._override_share + (step if active else -step), 0.0, 1.0)
        direct_deg = -gains.tail_deg * stick
        return tail_deg + self._override_share * (direct_deg - tail_deg)

    def _integrate(self, error_deg: float, stability_deg: float, dt_s: float) -> None:
        """Slowly remove any remaining error, unless the tail is at its limit anyway."""
        gains = self._gains
        request_deg = error_deg + self._integral_deg + stability_deg
        limit = gains.tail_limit_deg
        excess_deg = request_deg - clamp(request_deg, -limit, limit)
        push = error_deg - gains.windup_gain * excess_deg
        self._integral_deg = clamp(
            self._integral_deg + gains.integral_per_s * push * dt_s,
            -gains.integral_limit_deg,
            gains.integral_limit_deg,
        )

    def _limited_alpha(self, sensors: _Sensors) -> float:
        return clamp(sensors.alpha_deg, self._gains.alpha_min_deg, self._gains.alpha_max_deg)

    def _steady_g(self, alpha_deg: float) -> float:
        """Replaces the pilot's trim wheel, which this simulator does not have.

        In level flight at a steep alpha, a sensor along the aircraft's own axes reads
        cos(alpha), not 1. Without this, slow level flight would slowly turn into a climb.
        """
        return self._gains.steady_g_per_alpha * (cos(radians(alpha_deg)) - 1.0)

    def _pseudo_alpha(self, rolling_degps: float) -> float:
        limit = self._limit
        return limit.pseudo_alpha_deg(limit.pseudo_alpha_per_degps * rolling_degps)

    def _alpha_limiter(
        self, alpha_deg: float, turning_degps: float, sensors: _Sensors
    ) -> tuple[float, float]:
        """How many g to take away from the pilot because alpha is getting too large."""
        gains = self._gains
        alpha_deg += (
            gains.alpha_limit_rate_lead
            * gains.alpha_limit_rate_gain_by_kpa(sensors.pressure_kpa)
            * turning_degps
        )
        return (
            gains.alpha_limit_soft_g_per_deg * max(0.0, alpha_deg - gains.alpha_limit_soft_deg),
            gains.alpha_limit_hard_g_per_deg * max(0.0, alpha_deg - gains.alpha_limit_hard_deg),
        )

    def _loop_gain(self, sensors: _Sensors) -> float:
        return self._gains.loop_deg_per_g * self._gains.loop_gain_by_kpa(sensors.pressure_kpa)


class _RollAxis:
    """Figure 64: the stick asks for a roll rate. Figure 35(b): less is allowed when risky."""

    def __init__(self, gains: Gains) -> None:
        roll = gains.roll
        self._gains = roll
        self._limit = gains.roll_rate_limit
        self._spin = gains.spin_prevention
        self._gradient = gains.stick.roll_command_degps
        self._stick = _smoothing(gains.stick.smoothing_per_s)
        self._command = _EasedCommand(
            roll.command_smoothing_per_s, roll.command_easing, roll.command_easing_per_s
        )
        self._rate = _smoothing(roll.rate_smoothing_per_s)
        # Stops the measured roll rate from exciting vibration of the airframe.
        self._notch = SecondOrder(
            (roll.notch_top_s2, roll.notch_top_s1, roll.notch_s0),
            (roll.notch_bottom_s1, roll.notch_s0),
        )

    def settle(self, sensors: _Sensors) -> None:
        self._stick.settle(0.0)
        self._command.settle(0.0)
        self._notch.settle(self._rate.settle(sensors.p_degps))

    def update(
        self,
        stick: float,
        alpha_deg: float,
        yaw_rate_degps: float,
        tail_deg: float,
        sensors: _Sensors,
        dt_s: float,
    ) -> float:
        """Return the aileron angle, right wing up positive."""
        gains, spin = self._gains, self._spin
        wanted_degps = self._gradient(self._stick.update(clamp(stick, -1.0, 1.0), dt_s))
        highest = self._highest_command(tail_deg, sensors)
        wanted_degps = self._command.update(clamp(wanted_degps, -highest, highest), dt_s)
        rolling_degps = self._notch.update(self._rate.update(sensors.p_degps, dt_s), dt_s)
        if alpha_deg >= spin.alpha_deg:
            # The pilot is cut off: the ailerons now only fight the start of a spin. They roll
            # the aircraft TOWARDS the yaw rate. Figure 64(a) prints the opposite sign, but
            # pages 25-26 of the report and the flight in figure 46 agree with this one.
            error_degps = -spin.roll_degps_per_yaw_degps * yaw_rate_degps
        else:
            error_degps = rolling_degps - wanted_degps
        gain = gains.aileron_per_degps * gains.loop_gain_by_kpa(sensors.pressure_kpa)
        return clamp(gain * error_degps, -gains.aileron_limit_deg, gains.aileron_limit_deg)

    def _highest_command(self, tail_deg: float, sensors: _Sensors) -> float:
        """Fast rolling pitches the nose up. Ask for less when the tail could not stop that."""
        limit = self._limit
        reduction = (
            limit.degps_per_kpa * max(0.0, limit.low_pressure_kpa - sensors.pressure_kpa)
            + limit.degps_per_alpha * max(0.0, sensors.alpha_deg - limit.alpha_deg)
            + limit.degps_per_tail * max(0.0, tail_deg - limit.tail_down_deg)
        ) * limit.share_by_roll_degps(abs(sensors.p_degps))
        return self._gradient(1.0) - min(reduction, limit.max_reduction_degps)


class _YawAxis:
    """Figure 65: damps swinging and keeps the nose pointed into the wind during rolls.

    Figure 35(a): the pedals fade out at high alpha and during fast rolls.
    """

    def __init__(self, gains: Gains) -> None:
        yaw = gains.yaw
        self._gains = yaw
        self._spin = gains.spin_prevention
        self._gradient = gains.stick.rudder_command_deg
        self._pedals = _smoothing(gains.stick.smoothing_per_s)
        self._rate = _smoothing(yaw.rate_smoothing_per_s)
        self._lead = FirstOrder(yaw.lead_ratio, yaw.lead_pole_per_s, yaw.lead_pole_per_s)
        self._washout = FirstOrder(yaw.washout_gain, 0.0, yaw.washout_per_s)

    def settle(self, sensors: _Sensors) -> None:
        self._pedals.settle(0.0)
        yaw_rate_degps = self._rate.settle(sensors.r_degps)
        swing = yaw_rate_degps - sensors.p_degps * radians(sensors.alpha_deg)
        self._washout.settle(self._lead.settle(swing))

    def filter_yaw_rate(self, sensors: _Sensors, dt_s: float) -> float:
        return self._rate.update(sensors.r_degps, dt_s)

    def update(
        self,
        pedals: float,
        alpha_deg: float,
        yaw_rate_degps: float,
        aileron_deg: float,
        sensors: _Sensors,
        dt_s: float,
    ) -> float:
        """Return the rudder angle, nose left positive."""
        gains, spin = self._gains, self._spin
        pilot_deg = (
            -self._gradient(self._pedals.update(clamp(pedals, -1.0, 1.0), dt_s))
            * gains.pedal_share_by_alpha_deg(alpha_deg)
            * gains.pedal_share_by_roll_degps(abs(sensors.p_degps))
        )
        # Rolling around the direction of flight (not around the nose) needs some yaw rate.
        # Only the difference from that amount is unwanted swinging.
        swing_degps = yaw_rate_degps - sensors.p_degps * radians(alpha_deg)
        damping = self._washout.update(self._lead.update(swing_degps, dt_s), dt_s)
        if alpha_deg >= spin.alpha_deg:
            automatic_deg = spin.rudder_per_yaw_degps * yaw_rate_degps
        else:
            automatic_deg = (
                gains.loop_gain
                * gains.loop_gain_by_kpa(sensors.pressure_kpa)
                * (damping + gains.side_g_gain * sensors.side_g)
                + self._interconnect(alpha_deg, sensors) * aileron_deg
            )
        return clamp(pilot_deg + automatic_deg, -gains.rudder_limit_deg, gains.rudder_limit_deg)

    def _interconnect(self, alpha_deg: float, sensors: _Sensors) -> float:
        """Rudder degrees per aileron degree, so that rolls do not swing the nose sideways."""
        gains = self._gains
        return gains.interconnect_per_alpha * alpha_deg - (
            gains.interconnect_offset_by_alpha_deg(alpha_deg)
            * gains.interconnect_offset_by_pressure_ratio(sensors.pressure_ratio)
        )


class _EasedCommand:
    """The loop in the middle of figure 64: a roll starts gently but stops at once."""

    def __init__(self, smoothing_per_s: float, easing: float, easing_per_s: float) -> None:
        self._smoothing = smoothing_per_s
        self._easing = easing
        self._easing_per_s = easing_per_s
        self.settle(0.0)

    def settle(self, value: float) -> None:
        self._value = self._followed = value

    def update(self, wanted: float, dt_s: float) -> float:
        """The follower trails the output. While the output grows, their gap holds it back.

        Both equations are solved together with the backward Euler rule, which is stable
        for any step: x' = a (wanted - k (x - f) - x) and f' = b (x - f).
        """
        a, b = self._smoothing * dt_s, self._easing_per_s * dt_s
        x, f = self._value, self._followed
        if x * f < 0.0:  # the follower only tracks one direction of roll at a time
            f = 0.0
        eased = (x + a * (wanted + self._easing * f / (1.0 + b))) / (
            1.0 + a + a * self._easing / (1.0 + b)
        )
        side = 1.0 if eased > 0.0 or (eased == 0.0 and wanted > 0.0) else -1.0
        growing = side * (eased - (f + b * eased) / (1.0 + b)) > 0.0
        self._value = eased if growing else (x + a * wanted) / (1.0 + a)
        self._followed = (f + b * self._value) / (1.0 + b)
        return self._value


def _without_broken_numbers(command: PilotCommand) -> PilotCommand:
    """A stick that sends nonsense counts as released."""
    axes = (command.pitch, command.roll, command.yaw, command.throttle)
    if all(map(isfinite, axes)):
        return command
    pitch, roll, yaw, throttle = (value if isfinite(value) else 0.0 for value in axes)
    return replace(command, pitch=pitch, roll=roll, yaw=yaw, throttle=throttle)


def _smoothing(speed_per_s: float) -> FirstOrder:
    return FirstOrder(0.0, speed_per_s, speed_per_s)
