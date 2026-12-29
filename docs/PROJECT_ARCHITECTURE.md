# Project architecture

Status: **approved 2026-12-24.** Section 5 describes the contracts as built in M0; the code in `src/f22sim/contracts` is the authority on exact names.

Related: [DEVELOPMENT_ROADMAP.md](DEVELOPMENT_ROADMAP.md) (what is built when) and [AGENT_RESPONSIBILITIES.md](AGENT_RESPONSIBILITIES.md) (who builds it).

## 1. What we are building

A Windows desktop 3D flight simulator with an F-22-inspired aircraft. The pilot tilts a homemade joystick (Arduino Uno + MPU9250) for pitch and roll, and uses the keyboard for thrust and rudder.

The Arduino only measures the stick's orientation and sends it over USB. Everything else happens on the PC.

**Out of scope:** weapons, multiplayer, real-world maps, and any claim of matching the real F-22's performance.

## 2. Technology

| Need | Choice | Why it suits this project |
|---|---|---|
| Language | Python 3.12, managed by uv | Already installed and familiar. uv's lock file gives every agent the same package versions. |
| 3D graphics | Panda3D 1.10.x | A C++ engine used from Python. Scenes are plain code, so agents' changes merge cleanly. |
| Maths | NumPy | Standard arrays and matrices. |
| USB serial | pyserial | Standard, and used in the owner's earlier Flight Computer project. |
| Settings | TOML, with CSV for aerodynamic tables | Easy to read and edit, supports comments, and TOML reading is built into Python. |
| Checks | pytest and ruff | Automatic tests and style checks before every merge. |
| Firmware | Arduino C++ using `Wire` | Matches the existing, working IMU code. |

Rejected: Unity and Unreal (heavy for 8 GB RAM and Intel UHD graphics), Godot (new language, and serial needs an add-on), C++ with OpenGL (too much effort spent on graphics plumbing).

## 3. The big picture

```
 Arduino + MPU9250                     Keyboard
        | USB text lines                  | keys (KeyState)
        v                                 v
 +-------------------- input --------------------+
 | read serial, check, centre, dead zone, curve  |
 +-----------------------------------------------+
        | PilotCommand       "what the pilot wants"
        v
 +---------------- flightcontrol ----------------+
 | fly-by-wire: stability, g and alpha limits    |<----+
 +-----------------------------------------------+     |
        | ControlOutputs     "what the surfaces do"    |
        v                                              |
 +------------------- physics -------------------+     |
 | air, aerodynamics, engines, motion (120 Hz)   |     |
 +-----------------------------------------------+     |
        | SimSnapshot        "what the aircraft is doing"
        +----------------------------------------------+
        |
        +------------> render   (3D world, cameras)
        +------------> ui       (HUD, menus, warnings)
```

`app` starts everything and passes the data along these arrows.

### Module rules

| Module | Job | May import from this project | Uses Panda3D? |
|---|---|---|---|
| `contracts` | Shared data types, settings types, unit conversions and quaternion helpers | nothing | no |
| `config` | Load and check TOML settings | `contracts` | no |
| `input` | Joystick and keyboard to `PilotCommand` | `contracts` | no |
| `flightcontrol` | `PilotCommand` to `ControlOutputs` | `contracts` | no |
| `physics` | `ControlOutputs` to `SimSnapshot` | `contracts` | no |
| `render` | Draw the world and aircraft | `contracts` | yes |
| `ui` | Draw the HUD and menus | `contracts` | yes |
| `app` | Connect everything; main loop | all | yes |

An automated test reads every file's imports and fails if a rule is broken.

**Why so strict?** If physics never touches graphics, we can test a whole flight in a fraction of a second with no window. If modules never import each other, one agent cannot break another's work by accident.

## 4. Conventions

Most flight simulator bugs are sign or unit mistakes. These rules apply everywhere.

| Topic | Rule |
|---|---|
| Units | SI inside: metres, seconds, kilograms, newtons, radians. Other units appear only in the USB message, config files, and on screen. |
| Names | Every physical quantity carries its unit: `roll_rad`, `altitude_m`, `thrust_n`. |
| Body axes | x forward, y right, z down. Same as the existing firmware. |
| World axes | North, east, down (NED), flat Earth. Altitude = −down. |
| Attitude | Unit quaternion `(w, x, y, z)`, rotating body vectors into world vectors. |
| Positive pitch / roll / yaw | Nose up / right wing down / nose right. |
| Positive control deflection | The direction that produces a positive pitch, roll or yaw moment. |
| Time | Seconds from `time.perf_counter()`. Do not use `time.monotonic()`: with Python 3.12 on Windows it advances only every 15.6 ms. |

- Textbook tables, including the F-16 data, often use the opposite deflection sign. `physics` converts them when loading, and nowhere else.
- Panda3D uses x right, y forward, z up. The conversion lives in one file, `render/frames.py`: `panda = (east, north, -down)`.

## 5. Contracts

A **contract** is an agreed data format between modules. All are Python dataclasses in `f22sim.contracts`, and immutable (`frozen=True`), so a receiver cannot change the sender's data. Vectors are tuples of floats.

They are written in M0 and then frozen. Attitude maths shared by several modules is in `contracts/rotations.py`, so the quaternion convention is written only once.

Only the orchestrator changes them (see change requests in [AGENT_RESPONSIBILITIES.md](AGENT_RESPONSIBILITIES.md)).

### `StickSample`: serial reader to input mapping
| Field | Meaning |
|---|---|
| `sequence: int` | Message counter, 0–65535, then back to 0 |
| `received_s: float` | PC time of arrival |
| `roll_rad, pitch_rad, yaw_rad: float` | Stick orientation, before centring |
| `flags: int` | Fault bits: 1 = IMU, 4 = compass (same numbers as the earlier project) |

### `KeyState`: app to input
| Field | Meaning |
|---|---|
| `held: frozenset[str]` | Actions held now, e.g. `"throttle_up"` |
| `pressed: frozenset[str]` | Actions that started since the last update, e.g. `"recentre"` |

`app` turns physical keys into action names. This keeps Panda3D out of `input`.

### `PilotCommand`: input to flight control
| Field | Meaning |
|---|---|
| `pitch, roll, yaw: float` | −1 to 1 |
| `throttle: float` | 0 to 1 (idle to full dry thrust) |
| `afterburner: bool` | Afterburner requested; effective only at full throttle |
| `speedbrake: bool` | Speed brake requested fully open |
| `pitch_override: bool` | Held to give the pilot full tail movement in a deep stall |
| `source: InputSource` | `JOYSTICK` or `KEYBOARD` |
| `stick_status: StickStatus` | `NOT_CONNECTED`, `CALIBRATING`, `OK`, `STALE` or `FAULT` |

### `ControlOutputs`: flight control to physics
| Field | Meaning |
|---|---|
| `tail_symmetric_rad` | Both tails together: pitch |
| `tail_differential_rad` | Each tail moves by this angle, in opposite directions: roll |
| `aileron_rad` | Roll |
| `flaperon_rad` | Both together, down positive: lift. The one exception to the deflection sign rule. |
| `rudder_rad` | Yaw |
| `nozzle_pitch_rad` | Thrust vectoring: pitch only |
| `leading_edge_flap_rad` | Down positive; moved automatically by flight control |
| `speedbrake_rad` | 0 closed, positive open |
| `throttle: tuple[float, float]` | Left and right engine, 0 to 1 |
| `afterburner: bool` | Both engines |

These are *requests*. `physics` applies actuator speed and position limits. An aircraft without a given control (the F-16 model has no vectoring) ignores it.

### `AircraftState`: the complete physical state
| Field | Meaning |
|---|---|
| `position_ned_m` | World position |
| `velocity_body_mps` | Velocity along body axes |
| `attitude` | Quaternion |
| `rates_body_radps` | Roll, pitch and yaw rates (p, q, r) |
| `fuel_kg` | Remaining fuel |
| `engine_power: tuple[float, float]` | Actual engine power, 0 to 1 dry and up to 2 with full afterburner |
| `controls: ControlOutputs` | Actual surface positions after actuator limits |

### `SimSnapshot`: physics to everyone else
| Field | Meaning |
|---|---|
| `time_s, step: float, int` | Simulated time and step number |
| `state: AircraftState` | As above |
| `airspeed_mps, mach, dynamic_pressure_pa` | Air data |
| `alpha_rad, beta_rad` | Angle of attack and sideslip |
| `load_factor_g` | Pilot's g; 1 in level flight |
| `altitude_m, climb_rate_mps` | Height above sea level and its rate |
| `height_above_ground_m` | Used from M6; equals altitude over flat ground at sea level |
| `accelerometer_body_g: Vector3` | What accelerometers at the centre of gravity read along the body axes; (0, 0, −1) when parked level |
| `on_ground, crashed: bool` | `on_ground` is used from M6. Until then `app` sets `crashed` and stops time when the aircraft touches the ground; R restarts |
| `warnings: frozenset[FlightWarning]` | `STALL`, `OVER_G`, `LOW_FUEL`, `GROUND_PROXIMITY` |

### `ViewFrame`: app to render and ui
| Field | Meaning |
|---|---|
| `snapshot: SimSnapshot` | Blended for this exact moment |
| `command: PilotCommand` | Throttle setting and stick status for the HUD |
| `keys: KeyState` | So `render` can react to the camera key, and later `ui` to menu keys (added in M7) |
| `frame_dt_s: float` | Real time since the last frame |
| `paused: bool` | Simulation is paused |

### Module interfaces

```python
class InputSystem(Protocol):
    def update(self, keys: KeyState, now_s: float, dt_s: float) -> PilotCommand: ...
    def reset(self, throttle: float) -> None: ...
    def close(self) -> None: ...

class FlightController(Protocol):
    def update(self, command: PilotCommand, snapshot: SimSnapshot, dt_s: float) -> ControlOutputs: ...
    def reset(self) -> None: ...

class FlightModel(Protocol):
    def trim(self, wanted: AircraftState) -> AircraftState: ...
    def step(self, controls: ControlOutputs, dt_s: float) -> SimSnapshot: ...
    def reset(self, initial: AircraftState) -> SimSnapshot: ...

class View(Protocol):          # implemented by both render and ui
    def update(self, frame: ViewFrame) -> None: ...
```

Each module offers one function that creates its implementation. `app` calls only these, so replacing a stub never requires a change in `app`:

| Function | In |
|---|---|
| `create_input(settings: ControlSettings)` | `f22sim.input` |
| `create_flight_controller(gains_file: Path)` | `f22sim.flightcontrol` |
| `create_flight_model(aircraft_dir: Path)` | `f22sim.physics` |
| `create_world_view(base: ShowBase, settings: ViewSettings, aircraft: str)` | `f22sim.render` |
| `create_ui(base: ShowBase, glass: HudGlass \| None)` | `f22sim.ui` |

`create_ui` returns a `View` with one extra attribute, `hud`: a node with the HUD symbols. `app` attaches it to the cockpit at the pilot's eye. `HudGlass` holds the four corners of the glass; it is `None` for an aircraft without one.

**Starting a flight:** `app` asks the model to `trim` the starting speed and height from `sim.toml`, which finds the pitch, throttle and controls for steady level flight. Each start and reset then uses that state, and `input` receives the matching throttle, so the aircraft does not lurch.

**Reporting bad files:** the `create_...` functions and `trim` raise `ConfigError` (in `contracts`) with a message naming the file and setting. `app` shows it without a traceback.

M0 supplies a simple stand-in (a "stub", in each module's `stub.py`), so every module can be developed before the others exist.

## 6. Timing

```
every drawn frame:
    read keys and the newest stick sample       -> PilotCommand
    add the elapsed real time to a "time bank"
    while the bank holds at least 1/120 s:
        flight control, then one physics step
        take 1/120 s out of the bank
    blend the last two snapshots                -> smooth motion
    draw world and HUD
```

- **Fixed steps** make the aircraft fly identically at any frame rate, and make tests repeatable.
- The bank is capped at 0.25 s. After a long freeze the simulation loses time instead of trying to catch up forever.
- Everything runs on one thread, except the serial reader. That thread stores only the newest `StickSample`, protected by a lock.
- Pausing stops adding time to the bank. Input still runs, with `dt_s = 0`, so the throttle does not move.
- The drawn picture is up to one physics step (8.3 ms) behind the newest physics state. That is the price of smooth blending, and too short to notice.

**Budget:** each 1/120 s step lasts 8.3 ms. Flight control plus physics should use at most 25% of it (about 2 ms), leaving room for drawing. This is unproven in Python and is measured in M2. If it fails, the hot code is optimised (for example with Numba) without changing any contract.

## 7. Joystick

### Firmware
Adapted from the owner's `1_BENCH_Flight_Computer.ino`, which remains unmodified.

| Keep | Remove | Change |
|---|---|---|
| IMU setup, reading, still-calibration, attitude filter, compass support, loose-wire recovery | BMP180, SD card, altitude filter | New message format; 100 messages per second instead of 20; missing compass is not an error |

If the Uno cannot sustain 100 per second, 50 is acceptable. M1 measures it.

### USB message
115200 baud, one text line per sample:

```
JOY,1,seq,time_ms,roll_deg,pitch_deg,yaw_deg,flags*CS
```

- `1` is the protocol version.
- `CS` is two hexadecimal digits: every character before `*` combined with XOR.
- `INFO,<text>` and `ERROR,<text>` lines report start-up progress and faults, without a checksum.
- The PC ignores any line that is incomplete, has a bad checksum, or has an unknown version, and counts them for diagnostics.

### From tilt to command
1. Subtract the centre position (set at start, or with C). Wrap yaw at ±180°.
2. Apply inversion if configured.
3. Apply the dead zone, so a hand tremor does nothing.
4. Scale so that the maximum tilt (default 35°) gives 1, and clamp.
5. Apply the response curve, for finer control near the centre.

All five are settings in `config/controls.toml`; changing them never needs a firmware upload.

### Things to know
- **Opening the USB port restarts an Uno.** It then recalibrates, so the stick must be held still. The UI shows `CALIBRATING`.
- **Lost signal:** after 250 ms without a valid sample the status becomes `STALE` and pitch, roll and yaw return to neutral. Throttle is kept. The pilot can use the arrow keys.
- **IMU yaw is off by default.** It depends on the compass, which indoor metal, speakers and motors disturb. The Q and E keys work the rudder.
- Only one program can use the port, so close the Arduino Serial Monitor first.

### Keys
All keys can be changed in `config/controls.toml`. Esc quits.

| Key | Action | Key | Action |
|---|---|---|---|
| Shift / Ctrl | Throttle up / down | C | Re-centre stick |
| B | Afterburner on / off | V | Change camera |
| Q / E | Rudder left / right | P | Pause |
| Arrows | Backup stick | R | Reset flight |
| Space | Speed brake open / closed | A / D / S / W | Hold to look left / right / down / back in the cockpit |
| O | Hold: pitch override, to rock out of a deep stall. Acts only above 29° angle of attack | | |

## 8. Physics

| Part | Approach |
|---|---|
| Motion | 6 degrees of freedom, quaternion attitude, RK4 integration, mass changing with fuel |
| Atmosphere | International Standard Atmosphere to 32 km |
| Aerodynamics | Coefficients from tables over alpha, beta, Mach and deflection, plus rate damping; includes stall and transonic drag rise |
| Engines | Two, with spool delay, thrust varying with altitude and Mach, afterburner, fuel burn |
| Thrust vectoring | Nozzle pitch, limited to ±20° |
| Actuators | Position and speed limits |

### Fly-by-wire
Fighters like this are deliberately unstable and need a computer to be flyable. `flightcontrol` interprets the stick as a request: pitch asks for g (or alpha at low speed), roll asks for a roll rate, and yaw asks for sideslip. It enforces g and alpha limits and adjusts its strength with dynamic pressure.

### Data and honesty
Real F-22 aerodynamic data is **not public**. Every number in the aircraft files is tagged with its origin:

| Tag | Meaning |
|---|---|
| `published` | From a cited public source: dimensions, weights, thrust class |
| `estimated` | Our calculation or educated guess: tables, inertias |
| `tuned` | Adjusted so it flies well |

### Why an F-16 model as well?
Detailed F-16 data has been published by NASA and in the textbook by Stevens and Lewis, with results to compare against. We load that first. If our results match, the equations are right, and any later strangeness comes from the F-22-inspired *data*. The F-16 model is a test tool and also lets M4 fly early.

There are two F-16 folders. `f16_validation` is the simplified textbook model. Its data never change, so it always shows whether the equations are still right. (Above 20 km it uses the improved atmosphere.) `f16` is the realistic model that the owner flies: an early F-16A, because that is the version NASA published the most data about.

## 9. Graphics and UI

- Original low-poly aircraft and terrain, built in code or as original assets.
- Chase and cockpit cameras; sky, distance fog, simple ground with visible texture so speed can be felt.
- Target 60 frames per second at 1080p, minimum 30, on the Intel UHD laptop, with quality settings.
- **Floating origin:** graphics cards lose precision far from zero, which makes objects shake. The camera stays near the graphics origin and the world moves around it. Only `render` knows about this.
- HUD: airspeed, altitude, heading, attitude ladder, g, alpha, Mach, throttle, stick status and warnings.

## 10. Configuration

| File | Contents |
|---|---|
| `config/sim.toml` | Step rate, starting height, speed, heading and fuel, chosen aircraft |
| `config/controls.toml` | COM port (or automatic), dead zone, curve, maximum tilt, inversion, yaw source |
| `config/graphics.toml` | Resolution, quality, view distance, field of view |
| `config/aircraft/<name>/` | Mass, geometry, engine and aerodynamic tables |
| `config/flightcontrol/<name>.toml` | Fly-by-wire gains and limits |

`f22sim.config` loads the first three into settings dataclasses defined in `contracts`. `physics` and `flightcontrol` load their own aircraft files from a path supplied by `app`. Every setting must be present; there are no hidden defaults. Invalid values stop the program at start-up with a message naming the file and setting.

## 11. Directory structure

```
C:\dev\F22_simulator\
  README.md            CLAUDE.md
  pyproject.toml       uv.lock            (created in M0)
  docs\                the three planning documents
  config\
    sim.toml  controls.toml  graphics.toml
    aircraft\f16\   aircraft\f16_validation\   aircraft\f22_inspired\
    flightcontrol\
  firmware\joystick\joystick.ino
  src\f22sim\
    contracts\  config\  input\  flightcontrol\
    physics\    render\  ui\     app\
  assets\              original models and textures only
  tools\
    fake_joystick.py   simulated stick, for work without hardware
    stick_monitor.py   shows live stick data
  tests\
    contracts\  config\  input\  flightcontrol\
    physics\    render\  ui\     app\   integration\
```

Folders without content yet hold an empty `.gitkeep` file, because Git does not store empty folders. Delete it when adding the first real file.

## 12. Testing

| Level | Example | Window or hardware? |
|---|---|---|
| Unit | A damaged USB line is rejected; standard atmosphere matches published values | No |
| Physics validation | F-16 results match published ones; energy behaves sensibly | No |
| Integration | Fake joystick to physics: pulling back raises the nose | No |
| Architecture | Import rules in section 3 | No |
| Graphics smoke test | A window opens, draws and closes off-screen | Off-screen |
| Hands-on | Real joystick, how it feels to fly | Yes: the owner |

## 13. Risks

| Risk | Response |
|---|---|
| Python physics too slow | Measured in M2, before anything depends on it; optimisation path in section 6 |
| Low frame rate on Intel UHD | Simple scenery, quality settings, measured in M3 |
| High fidelity delays flying | M4 flies on F-16 data first |
| Estimated data makes the aircraft unflyable | Validated equations, fly-by-wire, and all numbers tunable in files |
| Sign errors between modules | One convention table, plus integration tests for each axis |
| Agents conflict | Single owner per folder, frozen contracts, one merge at a time |
