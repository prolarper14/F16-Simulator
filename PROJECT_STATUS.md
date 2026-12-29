# Project status

**Checked on 25 December 2026, after merging the HUD: `main` at `69d51fd`, 1302 tests pass.** What is happening now: [CURRENT_SESSION.md](CURRENT_SESSION.md). This file goes out of date as work continues. When it disagrees with Git, trust Git: [RESUME_INSTRUCTIONS.md](RESUME_INSTRUCTIONS.md) section 3 shows how to check.

Related files: [TASKS.md](TASKS.md) (what is left), [AGENT_LOG.md](AGENT_LOG.md) (who did what), [RESUME_INSTRUCTIONS.md](RESUME_INSTRUCTIONS.md) (how to continue).

## Objective

A desktop 3D flight simulator for Windows, flown with a homemade Arduino Uno and MPU9250 joystick, with thrust on the keyboard. The Arduino only reads the stick; the PC does the simulation.

The owner's priorities, in order:
1. Physics as close to a real F-16 as open sources allow.
2. A cockpit that copies a real F-16's, and a matching exterior. We chose the early **F-16A**.
3. The chase camera, animation and background stay as they are. The owner likes them.
4. Work is split among agents, and an agent that did not write the code checks it.

An F-22-inspired aircraft follows later, in M5.

## Where we are

**You can fly the realistic F-16A.** The joystick or the arrow keys steer it through its flight computer. The joystick has only been tested with a simulated one. The independent test flights (4.7) are left in M4.

| Milestone | State |
|---|---|
| M0 Foundation | Merged |
| M1 Joystick | Merged. **Never tested on the real joystick**: that is the owner's check |
| M2 Physics core | Merged |
| M3 World and view | Merged; the owner has seen it and likes it |
| M4 Realistic F-16A | In progress |
| M5 F-22-inspired, M6 Runway, M7 Finish | Not started |

What `uv run f22sim` does today on `main`: you start in the air in the F-16A with the realistic physics (`f16`) and steer it. All controls in [README.md](README.md) are connected. Speed, height, g, throttle and warnings are shown in the corner. Touching the ground stops the flight until R is pressed.

## Architecture and technologies

Python 3.12, Panda3D 1.10 (3D), NumPy, pyserial, TOML and CSV settings, uv, pytest, ruff; Arduino C++ firmware.

```
Arduino --USB--> input --PilotCommand--> flightcontrol --ControlOutputs--> physics
Keyboard ------>                                                             |
                                                           render, ui <-- SimSnapshot
```

- Physics runs in fixed steps, 120 per second, whatever the frame rate.
- Modules import only `f22sim.contracts`. Only `app` connects them. A test enforces this.
- Details: [docs/PROJECT_ARCHITECTURE.md](docs/PROJECT_ARCHITECTURE.md).

## Completed: on `main`

1302 tests passed at `69d51fd`, and ruff was clean.

| Feature | Where | Evidence |
|---|---|---|
| Main loop, settings, shared contracts | `src/f22sim/app`, `config`, `contracts` | Tests, review |
| Joystick reading, keyboard, Arduino firmware | `src/f22sim/input`, `firmware/joystick`, `tools` | Tests with a fake joystick and a simulated sensor; compiled for the Uno. Not run on hardware |
| Textbook F-16 physics, kept as a fixed reference | `src/f22sim/physics`, `config/aircraft/f16_validation` | Within 0.02% of a published check case ([VALIDATION.md](config/aircraft/f16_validation/VALIDATION.md)) |
| Realistic F-16A engine, fuel and weight | `config/aircraft/f16/propulsion` | Compared with public figures ([PERFORMANCE.md](config/aircraft/f16/PERFORMANCE.md)) |
| Realistic F-16A aerodynamics from NASA wind tunnel data | `config/aircraft/f16/aero` | Equations rebuilt independently; 194 values checked ([AERODYNAMICS.md](config/aircraft/f16/AERODYNAMICS.md)) |
| World, sky, chase camera, first jet | `src/f22sim/render` | Tests, review, owner's approval |
| F-16A exterior and closer chase camera | `src/f22sim/render/f16_exterior.py` | Tests and one review. The fixes after that review were checked by the orchestrator only ([F16_EXTERIOR.md](src/f22sim/render/F16_EXTERIOR.md)) |
| F-16A cockpit with working instruments, fitted into the exterior | `src/f22sim/render/f16_cockpit` | Tests and two reviews ([F16_COCKPIT.md](src/f22sim/render/F16_COCKPIT.md)) |
| F-16 flight computer with limits, spin prevention and pitch override | `src/f22sim/flightcontrol`, `config/flightcontrol` | Tests and three reviews ([F16_FLIGHT_CONTROL.md](config/flightcontrol/F16_FLIGHT_CONTROL.md)) |
| Everything connected, ground stop | `src/f22sim/app` | Tests from joystick message to motion; one review. The fixes after that review were checked by the orchestrator only |
| HUD on the cockpit glass, warnings and messages | `src/f22sim/ui` | Tests; one review and a recheck ([F16_HUD.md](src/f22sim/ui/F16_HUD.md)) |

## In development: on branches, not on `main`

Nothing. All `m4-...` branches are merged; their folders can be removed (task 4.9).

## Known bugs and technical issues

**Physics**
- Top speed at 40,000 ft is Mach 1.84; public figures are just over 2. The cause is unknown (thrust, drag or both). The numbers were deliberately not adjusted to fit.
- Climb is about 60,600 ft/min against a public 50,000.
- Effects of high speed on the aerodynamics are estimates. So are forces beyond about 90° or below -20° angle of attack.
- The speed brake's drag (0.030), its missing lift and part of its pitching moment are estimates. No public figure was found.
- The speed brake alone may not end every deep stall, according to NASA. The manual pitch override (hold O and rock) freed every stuck case tried with correct timing.
- After a pull, the nose keeps rising hands off until the aircraft runs out of speed and tumbles. Very low speed can end in a deep stall. NASA found the same; see the guide.
- With 30% stronger surfaces and an extra step of delay, the aircraft can shake in dives at 150-170 kPa. The normal settings are calm there.
- The highest roll rate is about 218° per second (reported by the author), although the computer can command 308. The only public figure found is about 240, without conditions.

**Graphics**
- The cockpit is not proven 1:1. Some lights and switches may come from later F-16s, and some positions are estimates ([F16_COCKPIT.md](src/f22sim/render/F16_COCKPIT.md)).
- HUD: ladder numbers blink briefly under the heading box in turns. A suggested fix, not tried: one more area in `NO_LADDER_NUMBERS` in `ui/symbols.py`. The symbols follow photographs of a probably updated F-16A, not a proven early one.
- The wing join at BL 137.5 may show faint dots, like the one at BL 54 that was fixed. Not checked.
- Memory grows when Panda3D draws without a window. Long memory tests need a visible window.

**Project**
- The public copy on GitHub holds the files, not the full history. The history is only on the owner's laptop.
- The laptop has 8 GB of memory: run few agents at once.
- Some textbook F-16 numbers came through two projects with the GPL-3.0 licence (numbers only, no code). See [VALIDATION.md](config/aircraft/f16_validation/VALIDATION.md).

No dependencies are missing: `uv lock --check` and `uv sync --locked --check` passed.

## Important design decisions

- **F-16A, inside and out.** Its dials can be copied more faithfully than a later F-16's screens, and it matches NASA's data.
- **`f16_validation` never changes.** It is the yardstick that separates mistakes in the code from doubtful data.
- **Every number is tagged** as published, estimated or tuned. Nothing is adjusted silently to reach a famous figure.
- **Open sources only.** No leaked or restricted manuals, and nothing copied from games or commercial models.
- **The pilot's eye** is at `PILOT_EYE` in `f16_exterior.py`: 4.387 m forward and 0.935 m above the centre of gravity. The cockpit must use it.
- **Use `time.perf_counter()`.** `time.monotonic()` was too coarse on this laptop.
- **One branch and one folder per agent.** Branches are merged one at a time, and all tests are repeated afterwards.
- **The original `Flight Computer` project is never edited.**
- **Nothing is pushed or published** without the owner's permission.

## Exact next steps

1. The owner flies it (4.10) and tests the real joystick (1.8).
2. Have an agent that wrote none of the code test-fly it (4.7).
