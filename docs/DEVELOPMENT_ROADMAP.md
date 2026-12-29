# Development roadmap

Status: **approved 2026-12-24.** M0 to M3 are merged; M1 is waiting for the hardware check. M4 is in progress: the F-16A flies with its flight computer; the independent test flights (4.7) remain. Terms and module names are defined in [PROJECT_ARCHITECTURE.md](PROJECT_ARCHITECTURE.md); roles in [AGENT_RESPONSIBILITIES.md](AGENT_RESPONSIBILITIES.md).

## Overview

```
              +--> M1 Joystick -------+
M0 Foundation +--> M2 Physics core ---+--> M4 First flight --> M5 F-22-inspired --> M6 Runway --> M7 Finish
              +--> M3 World and view -+
```

M1, M2 and M3 need only M0, so three agents can do them at the same time. Everything after M4 is mostly in sequence.

| Milestone | What you can see at the end | Needs |
|---|---|---|
| M0 Foundation | An empty window opens; all checks pass | Architecture approval |
| M1 Joystick | Live stick readings on the PC | M0 |
| M2 Physics core | A report comparing our F-16 results with published ones | M0 |
| M3 World and view | An aircraft moving through a 3D world on a scripted path | M0 |
| M4 First flight | **You fly with your joystick** | M1, M2, M3 |
| M5 F-22-inspired model | Thrust vectoring, afterburner, full fly-by-wire | M4 |
| M6 Runway | Take-off, landing, crashes | M5 |
| M7 Finish | Menus, sound, a program you can double-click | M6 |

A milestone is done when its acceptance checks pass, its branches are merged, and you have tried it.

## M0 Foundation

| ID | Task | Role | Needs |
|---|---|---|---|
| 0.1 | `pyproject.toml`, `uv.lock`, folders, pytest and ruff | Orchestrator | – |
| 0.2 | Contracts, unit conversions, blending of two snapshots | Orchestrator | 0.1 |
| 0.3 | Config loader with clear errors, default TOML files | Orchestrator | 0.2 |
| 0.4 | Stubs for every module; main loop; empty window | Orchestrator | 0.2, 0.3 |
| 0.5 | Import-rule test and fixed-step loop tests | Orchestrator | 0.4 |

One role does all of this because everybody else depends on it.

**Acceptance**
- `uv run pytest` and `uv run ruff check` pass from a fresh copy.
- `uv run f22sim` opens and closes a window without errors.
- The import-rule test fails when a forbidden import is added on purpose.
- The same inputs give the same physics steps at 30 and 60 frames per second.
- An invalid setting produces a message naming the file and setting.

**Owner check:** read the contracts. They are expensive to change later.

## M1 Joystick

| ID | Task | Role | Needs |
|---|---|---|---|
| 1.1 | Message parser and checksum | Joystick | M0 |
| 1.2 | `fake_joystick.py` | Joystick | 1.1 |
| 1.3 | Serial reader thread, port detection, stale and reconnect handling | Joystick | 1.1 |
| 1.4 | Mapping: centre, dead zone, range, curve | Joystick | M0 |
| 1.5 | Keyboard throttle, rudder and backup stick | Joystick | M0 |
| 1.6 | Trimmed firmware | Joystick | 1.1 |
| 1.7 | `stick_monitor.py` | Joystick | 1.3, 1.4 |

**Acceptance**
- Damaged, cut-off and wrong-version lines are rejected without crashing.
- Losing the signal for 250 ms neutralises the stick, keeps throttle, and reports `STALE`.
- The firmware compiles for the Uno.

**Owner check (needs your hardware):** upload the firmware and run the monitor.
- Tilting right shows positive roll; pulling back shows positive pitch.
- Readings stay within about 1° while the stick is still.
- At least 50 messages per second arrive.
- Unplugging and reconnecting USB recovers.

## M2 Physics core

| ID | Task | Role | Needs |
|---|---|---|---|
| 2.1 | Standard atmosphere | Physics | M0 |
| 2.2 | Rigid-body motion with quaternions and RK4 | Physics | M0 |
| 2.3 | Table loading, checking and interpolation | Physics | M0 |
| 2.4 | F-16 aerodynamics and engine from published data, with citations | Physics | 2.1–2.3 |
| 2.5 | Trim finder: controls that hold steady level flight | Physics | 2.4 |
| 2.6 | Validation report and speed measurement | Physics | 2.5 |

**Acceptance**
- Atmosphere values match published ones within 0.1%.
- Without aerodynamics or thrust, the aircraft falls as basic physics predicts.
- With no forces or moments acting, energy and angular momentum stay constant within a stated tolerance.
- F-16 results match a published check case. The source and tolerance are recorded in the test.
- Physics alone uses at most 1.5 ms per step on your laptop, leaving 0.5 ms for flight control. The measured number is reported either way.

**Owner check:** read the one-page validation summary.

## M3 World and view

| ID | Task | Role | Needs |
|---|---|---|---|
| 3.1 | Axis conversion and floating origin | Graphics | M0 |
| 3.2 | Terrain, sky, fog, lighting | Graphics | 3.1 |
| 3.3 | Original low-poly aircraft with moving surfaces | Graphics | 3.1 |
| 3.4 | Chase and cockpit cameras | Graphics | 3.1 |
| 3.5 | Scripted flight path for testing without physics | Graphics | 3.1 |

**Acceptance**
- Tests confirm that nose up, right bank and heading east look correct after conversion.
- No visible shaking 100 km from the start.
- At least 30 frames per second at 1080p on your laptop, aiming for 60. The measured number is reported.

**Owner check:** watch the scripted flight and comment on the look.

## M4 First flight, in a realistic F-16

The owner decided on 2026-12-24 that realistic physics comes first, and asked for a cockpit that copies the real F-16's. Work therefore goes into a realistic F-16 before the F-22-inspired model. The aircraft is an early F-16A inside and out: its dials and switches can be copied more faithfully than the F-16C's screens, and it matches the NASA data. The F-22-inspired model built in M3 is kept for M5.

| ID | Task | Role | Needs |
|---|---|---|---|
| 4.1 | Aerodynamics from NASA's full wind tunnel data, including leading-edge flaps, speed brake, high angles of attack, and the effects of high speed | Physics (aerodynamics) | M2 |
| 4.2 | Engine, fuel, weight and balance, and a comparison of performance with public figures | Physics (performance) | M2 |
| 4.3 | The F-16's flight control system, from NASA's published description | Flight control | M2 |
| 4.4 | F-16A cockpit interior and exterior, copied from public references | Graphics | M3 |
| 4.5 | HUD and working cockpit instruments | UI, Graphics | 4.4 |
| 4.6 | Connect all modules in `app`; integration tests with the fake joystick | Orchestrator | M1, M3, 4.1, 4.2, 4.3 |
| 4.7 | Verification by an agent that wrote none of the code: flight tests against published F-16 behaviour | Reviewer | 4.6 |

**Acceptance**
- In tests, each stick direction moves the aircraft the correct way.
- Hands off, the aircraft holds roughly level flight for 60 simulated seconds.
- Full-stick tests stay within the real aircraft's g and angle-of-attack limits.
- Top speed, climb, turn and roll rates are compared with public figures. Every difference is written down.
- The `f16_validation` tests still pass unchanged.
- A 10-minute automatic run has no crash, no invalid numbers, and no steady memory growth.
- Flight control plus physics uses at most 2 ms per step.

**Owner check:** fly it. Tell us whether it feels too sensitive, slow or delayed.

## M5 F-22-inspired model

| ID | Task | Role | Needs |
|---|---|---|---|
| 5.1 | Geometry, mass and inertia, each tagged with its origin | Physics | M4 |
| 5.2 | Aerodynamic tables, including stall and Mach effects | Physics | 5.1 |
| 5.3 | Two engines, afterburner, fuel, thrust vectoring | Physics | 5.1 |
| 5.4 | Full fly-by-wire with g and alpha limits | Flight control | 5.2, 5.3 |
| 5.5 | HUD additions: g, alpha, Mach, fuel, afterburner | UI | M4 |
| 5.6 | Nozzle and afterburner visuals | Graphics | M4 |

**Acceptance**
- Trim exists across a stated range of speeds and altitudes.
- Full-stick tests across that range stay within the g and alpha limits.
- Top speed and climb are plausible against public figures. Differences are written down.
- All F-16 validation tests still pass.

**Owner check:** fly rolls, tight turns, slow flight and a stall.

## M6 Runway

| ID | Task | Role | Needs |
|---|---|---|---|
| 6.1 | Contract additions: gear and brake commands and keys | Orchestrator | M5 |
| 6.2 | Landing gear, brakes, ground contact, crash rules | Physics | 6.1 |
| 6.3 | Runway and gear visuals | Graphics | 6.1 |
| 6.4 | Gear and brake keys | Joystick | 6.1 |
| 6.5 | Ground handling in flight control | Flight control | 6.2 |
| 6.6 | Gear, crash and restart messages | UI | 6.1 |

**Acceptance**
- The parked aircraft stays still for 60 simulated seconds.
- An automatic take-off and a gentle landing both succeed; a hard one is recorded as a crash.

**Owner check:** take off, circle, and land.

## M7 Finish

| ID | Task | Role | Needs |
|---|---|---|---|
| 7.1 | Contract additions: menu keys, and menu requests from `ui` to `app` | Orchestrator | M6 |
| 7.2 | Main, pause and settings menus | UI | 7.1 |
| 7.3 | Joystick calibration screen | UI, with Joystick support | 7.1 |
| 7.4 | Original engine, wind and warning sounds | Graphics | M6 |
| 7.5 | Tuning from your feedback | Physics, Flight control | M6 |
| 7.6 | Windows package | Orchestrator | 7.2–7.5 |
| 7.7 | User guide, including joystick wiring | Orchestrator | 7.6 |

**Acceptance**
- The packaged program runs without Python installed.
- The user guide is enough to go from parts to a first flight.

**Owner check:** final flight and sign-off.
