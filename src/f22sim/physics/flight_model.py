"""The FlightModel contract: combines air, aerodynamics, engine and motion.

Until M6 there is no ground. Below altitude 0 the aircraft simply flies on, in
sea-level air, and height_above_ground_m becomes negative.
"""

from collections.abc import Callable
from math import cos, sin

from f22sim.contracts import (
    AircraftState,
    ConfigError,
    ControlOutputs,
    FlightWarning,
    SimSnapshot,
    Vector3,
)
from f22sim.contracts.rotations import (
    body_to_world,
    euler_from_quaternion,
    normalise,
    quaternion_from_euler,
)
from f22sim.contracts.units import STANDARD_GRAVITY_MPS2
from f22sim.physics.actuators import Actuator
from f22sim.physics.aerodynamics import Surfaces, flow_angles
from f22sim.physics.air_forces import air_forces
from f22sim.physics.aircraft_data import AircraftData
from f22sim.physics.atmosphere import Air, standard_air
from f22sim.physics.engine import (
    FULL_DRY_POWER,
    commanded_power,
    power_rate,
    thrust_and_fuel_flow,
)
from f22sim.physics.rigid_body import State, motion, rk4_step
from f22sim.physics.trim import CannotTrim, find_level_flight


def _move(actuator: Actuator | None, position_rad: float, request_rad: float, dt_s: float) -> float:
    return 0.0 if actuator is None else actuator.move(position_rad, request_rad, dt_s)


# The solver's state is the 13 numbers of rigid_body, then engine power and fuel.
_POWER, _FUEL = 13, 14


class AircraftFlightModel:
    """One aircraft in the air.

    The F-16 has one engine, but the contracts describe two. The average of the left and
    right throttle drives it, and both sides report the same power. Controls the F-16
    model lacks (flaperons, moving nozzle) are ignored and read 0. The tail halves turn
    against each other in step with the ailerons, as in NASA's measurements, whatever
    tail_differential_rad asks for. f16_validation also lacks the flap and speed brake.

    `air_at` and `gravity_mps2` can be replaced to reproduce published results, which
    used slightly different air and gravity.
    """

    def __init__(
        self,
        data: AircraftData,
        air_at: Callable[[float], Air] = standard_air,
        gravity_mps2: float = STANDARD_GRAVITY_MPS2,
    ) -> None:
        self._data = data
        self._air_at = air_at
        self._gravity_mps2 = gravity_mps2
        self._state: State | None = None
        self._surfaces = Surfaces()
        self._controls = ControlOutputs()
        self._time_s = 0.0
        self._step = 0

    # --- FlightModel contract ---

    def trim(self, wanted: AircraftState) -> AircraftState:
        if wanted.fuel_kg <= 0.0:
            raise ConfigError(
                f"{self._data.folder}: this aircraft cannot fly level with fuel_kg = "
                f"{wanted.fuel_kg:g}, because the engine needs fuel. "
                "Increase fuel_kg under [start] in sim.toml"
            )
        if self._data.fuel is not None and wanted.fuel_kg > self._data.fuel.capacity_kg:
            raise ConfigError(
                f"{self._data.folder}: fuel_kg = {wanted.fuel_kg:g} is more than the tanks hold "
                f"({self._data.fuel.capacity_kg:.0f} kg). Reduce fuel_kg under [start] in sim.toml"
            )
        airspeed_mps, _, _ = flow_angles(wanted.velocity_body_mps)
        altitude_m = -wanted.position_ned_m[2]
        try:
            level = find_level_flight(
                self._data,
                self._air_at(altitude_m),
                altitude_m,
                airspeed_mps,
                self._data.mass_without_fuel_kg + wanted.fuel_kg,
                self._gravity_mps2,
            )
        except CannotTrim as problem:
            raise ConfigError(
                f"{self._data.folder}: this aircraft cannot fly level at airspeed_mps = "
                f"{airspeed_mps:g} and altitude_m = {altitude_m:g}: {problem}. "
                "Change these under [start] in sim.toml"
            ) from None
        _, _, heading = euler_from_quaternion(wanted.attitude)
        return AircraftState(
            position_ned_m=wanted.position_ned_m,
            velocity_body_mps=(
                airspeed_mps * cos(level.alpha_rad),
                0.0,
                airspeed_mps * sin(level.alpha_rad),
            ),
            attitude=quaternion_from_euler(0.0, level.alpha_rad, heading),
            fuel_kg=wanted.fuel_kg,
            engine_power=(level.power, level.power),
            controls=ControlOutputs(
                tail_symmetric_rad=level.tail_rad,
                leading_edge_flap_rad=level.flap_rad,
                throttle=(level.power, level.power),
            ),
        )

    def reset(self, initial: AircraftState) -> SimSnapshot:
        controls = initial.controls
        self._state = (
            *initial.position_ned_m,
            *initial.velocity_body_mps,
            *normalise(initial.attitude),
            *initial.rates_body_radps,
            sum(initial.engine_power) / 2.0,
            initial.fuel_kg,
        )
        self._surfaces = Surfaces(
            controls.tail_symmetric_rad,
            controls.aileron_rad,
            controls.rudder_rad,
            controls.leading_edge_flap_rad,
            controls.speedbrake_rad,
        )
        self._controls = controls
        self._time_s = 0.0
        self._step = 0
        return self._snapshot(initial)

    def step(self, controls: ControlOutputs, dt_s: float) -> SimSnapshot:
        if self._state is None:
            raise RuntimeError("call reset() before step()")
        data, old = self._data, self._surfaces
        new = Surfaces(
            data.tail.move(old.tail, controls.tail_symmetric_rad, dt_s),
            data.aileron.move(old.aileron, controls.aileron_rad, dt_s),
            data.rudder.move(old.rudder, controls.rudder_rad, dt_s),
            _move(
                data.leading_edge_flap, old.leading_edge_flap, controls.leading_edge_flap_rad, dt_s
            ),
            _move(data.speed_brake, old.speed_brake, controls.speedbrake_rad, dt_s),
        )
        middle = Surfaces(
            0.5 * (old.tail + new.tail),
            0.5 * (old.aileron + new.aileron),
            0.5 * (old.rudder + new.rudder),
            0.5 * (old.leading_edge_flap + new.leading_edge_flap),
            0.5 * (old.speed_brake + new.speed_brake),
        )
        left, right = (max(0.0, min(1.0, side)) for side in controls.throttle)
        throttle = (left + right) / 2.0
        wanted_power = commanded_power(throttle, controls.afterburner)

        def rate_of_change(state: State, fraction: float) -> State:
            surfaces = old if fraction == 0.0 else new if fraction == 1.0 else middle
            return self.state_rates(state, surfaces, wanted_power)

        state = rk4_step(rate_of_change, self._state, dt_s)
        if state[_FUEL] < 0.0:
            state = (*state[:_FUEL], 0.0)

        self._state, self._surfaces = state, new
        self._time_s += dt_s
        self._step += 1
        power = state[_POWER]
        self._controls = ControlOutputs(
            tail_symmetric_rad=new.tail,
            tail_differential_rad=new.aileron * data.tail_per_aileron,
            aileron_rad=new.aileron,
            rudder_rad=new.rudder,
            leading_edge_flap_rad=new.leading_edge_flap,
            speedbrake_rad=new.speed_brake,
            throttle=(throttle, throttle),
            # Burning now: requested at full throttle, spun up past dry power, and fuelled.
            afterburner=min(wanted_power, power) > FULL_DRY_POWER and state[_FUEL] > 0.0,
        )
        return self._snapshot(
            AircraftState(
                position_ned_m=state[0:3],
                velocity_body_mps=state[3:6],
                attitude=state[6:10],
                rates_body_radps=state[10:13],
                fuel_kg=state[_FUEL],
                engine_power=(power, power),
                controls=self._controls,
            )
        )

    # --- Physics ---

    def state_rates(self, state: State, surfaces: Surfaces, wanted_power: float) -> State:
        """Rate of change of all 15 state numbers. Public for the validation tests."""
        force_n, moment_nm, fuel_flow = self._forces(state, surfaces)
        if state[_FUEL] <= 0.0:
            wanted_power = 0.0
        inertia = self._data.inertia
        if self._data.fuel is not None:
            inertia = self._data.fuel.inertia(inertia, state[_FUEL])
        return (
            *motion(
                state,
                force_n,
                moment_nm,
                self._data.mass_without_fuel_kg + max(state[_FUEL], 0.0),
                inertia,
                self._gravity_mps2,
                self._data.engine.spin_momentum_kgm2ps,
            ),
            power_rate(state[_POWER], wanted_power, self._data.engine.afterburner_rise_s),
            -fuel_flow,
        )

    def _forces(self, state: State, surfaces: Surfaces) -> tuple[Vector3, Vector3, float]:
        """Force and moment of air and engine, without gravity, and the fuel flow in kg/s."""
        altitude_m = -state[2]
        air = self._air_at(altitude_m)
        airspeed, alpha, beta = flow_angles(state[3:6])
        (x_n, y_n, z_n), moment_nm = air_forces(
            self._data.aero, air, airspeed, alpha, beta, state[10:13], surfaces
        )
        if state[_FUEL] <= 0.0:  # an empty tank: no thrust (the drag of a dead engine is left out)
            return (x_n, y_n, z_n), moment_nm, 0.0
        thrust_n, fuel_flow = thrust_and_fuel_flow(
            self._data.engine, state[_POWER], altitude_m, airspeed / air.speed_of_sound_mps
        )
        return (x_n + thrust_n, y_n, z_n), moment_nm, fuel_flow

    def _snapshot(self, public_state: AircraftState) -> SimSnapshot:
        state = self._state
        altitude_m = -state[2]
        air = self._air_at(altitude_m)
        airspeed, alpha, beta = flow_angles(state[3:6])
        climb_rate_mps = -body_to_world(state[6:10], state[3:6])[2]

        # An accelerometer feels every push except gravity.
        force_n, _, _ = self._forces(state, self._surfaces)
        weight_n = (self._data.mass_without_fuel_kg + state[_FUEL]) * self._gravity_mps2
        x_g, y_g, z_g = (axis_n / weight_n for axis_n in force_n)
        # Load factor: the part at right angles to the flight path. Measured this way it is
        # exactly 1 in level flight at any alpha.
        load_factor_g = x_g * sin(alpha) - z_g * cos(alpha)

        return SimSnapshot(
            time_s=self._time_s,
            step=self._step,
            state=public_state,
            airspeed_mps=airspeed,
            mach=airspeed / air.speed_of_sound_mps,
            dynamic_pressure_pa=0.5 * air.density_kgpm3 * airspeed * airspeed,
            alpha_rad=alpha,
            beta_rad=beta,
            load_factor_g=load_factor_g,
            altitude_m=altitude_m,
            climb_rate_mps=climb_rate_mps,
            height_above_ground_m=altitude_m,
            accelerometer_body_g=(x_g, y_g, z_g),
            warnings=self._warnings(alpha, load_factor_g, state[_FUEL], altitude_m, climb_rate_mps),
        )

    def _warnings(
        self, alpha: float, load_factor_g: float, fuel_kg: float, height_m: float, climb_mps: float
    ) -> frozenset[FlightWarning]:
        limits = self._data.warnings
        active = []
        if alpha > limits.stall_alpha_rad:
            active.append(FlightWarning.STALL)
        if not limits.min_load_factor_g <= load_factor_g <= limits.max_load_factor_g:
            active.append(FlightWarning.OVER_G)
        if fuel_kg < limits.low_fuel_kg:
            active.append(FlightWarning.LOW_FUEL)
        if height_m < limits.ground_height_m or height_m < -climb_mps * limits.ground_time_s:
            active.append(FlightWarning.GROUND_PROXIMITY)
        return frozenset(active)
