# Agent log

**Checked on 25 December 2026, after merging the HUD (`69d51fd`): all agents have finished and all their work is merged.** What is happening now: [CURRENT_SESSION.md](CURRENT_SESSION.md). Roles and file ownership: [docs/AGENT_RESPONSIBILITIES.md](docs/AGENT_RESPONSIBILITIES.md).

How to read "verified":
- **Verified:** the orchestrator ran the tests itself, and usually looked at pictures too.
- **Reported:** only the agent says so. Check before relying on it.

IDs are for continuing an agent from the original Claude session. A new session cannot use them, but can start a replacement from the notes below.

## Orchestrator (the main Claude session)

- **Owns:** contracts, settings, `app`, `docs`, root files, merging.
- **Done:** M0, all merges, keys for the speed brake, glancing and pitch override, closer F-16 chase camera.
- **Remaining:** task 4.9 in [TASKS.md](TASKS.md).

---

# Merged in the last session

The job lists are kept as history.

## 1. Aerodynamics

ID `a1105508badf76410` · branch `m4-aero` · folder `C:\dev\F22_worktrees\aero`

- **Files:** `src/f22sim/physics/tunnel_*.py`, `config/aircraft/f16/aero`, `config/aircraft/f16/AERODYNAMICS.md`, `tests/physics`.
- **Completed and verified:** F-16A aerodynamics from NASA TP-1538, merged as `6a38cc2`. Reviewed; the reviewer found nothing serious in the physics.
- **Current job:**
  1. The speed brake's pitching moment at 55–60° angle of attack: NASA's table III (p. 65) and figure 47 (p. 27) disagree. Use the better supported one.
  2. Add NASA's yaw and roll push at high angles of attack (figure 45), fading out below them.
  3. The speed brake's lift at high Mach uses low-speed data and gives 3.55 g at Mach 1.2. Find data, or a justified and tagged estimate.
- **State: finished, reviewed twice, merged as `16abc24`.** The final design is described in `AERODYNAMICS.md`; point 1 and 3 above were solved differently: the brake now has its own estimated drag and no lift.
- **Remaining:** nothing.
- **Coordination:** flight control must repeat its measurements on this.

## 2. Flight control

ID `a20b810fb2504349b` · branch `m4-flcs` · folder `C:\dev\F22_worktrees\flcs`

- **Files:** `src/f22sim/flightcontrol`, `config/flightcontrol`, `tests/flightcontrol`.
- **Completed and verified:** the F-16 flight computer from NASA TP-1538, at `3cc3a77` (937 tests). Reviewed twice. The reviewers confirmed the gains, limits and spin prevention sign.
- **Current job, from the second review:**
  1. Manual pitch override (`PilotCommand.pitch_override`, hold O) to rock out of a deep stall. No jump when pressed or released.
  2. Say honestly that the speed brake does not end every deep stall.
  3. Correct "at most 0.45 g" from the speed brake; add supersonic tests; explain the 10.7 g seen without it.
  4. Space switches the brake on and off; it is not held.
  5. Lower the high-speed pitch gain if cheap, or document the thin margin for delay.
  6. Limit "within 2 m" to trimmed starts. State the achieved roll rate (211° per second measured, 308 commanded) and explain it.
  7. A test that catches a pseudo-alpha filter 10 times too fast.
  8. Treat broken (NaN) stick numbers as neutral.
- **State: finished, reviewed three times, merged as `4709391`; corrections at `15c9815` merged in `c207978`.** Everything below in this section is history.
- **Earlier pause at `cc8b89a` (marked WIP).** On resuming, the orchestrator ran all tests: 999 pass, style clean, only owned files changed. The measurements below are reported by the agent only:

  | Point | State |
  |---|---|
  | 1 Override | Done, tested. Rocking freed 17 of 17 stuck cases in 5-18 s, also at centre of gravity 0.375, where the brake fails. Not measured: 0.375 together with the sideways push |
  | 2 Brake claims | Tests done; document **not done** |
  | 3 Brake g | Supersonic tests written but not run since the last edit; document **not done**. The 10.3 g peak without the brake comes from full rudder during a full pull (8.5 g without rudder); NASA's law limits the commanded g, not the felt g |
  | 4 "Held" wording | **Not done** |
  | 5 Gain | Lowered from 43 kPa upward; suite not rerun. +30% surfaces with 2 steps of delay is now stable. Cost: 0.1-0.3 s slower, and the brake peak at Mach 1.2 rose from 3.5 to 4.8 g with the old brake data |
  | 6 Roll rate | Measured 218° per second with 11 of 21.5° aileron. Reported cause: NASA's control law. The only public figure found is about 240, without conditions. Document **not done** |
  | 7 Filter test | Done, passed |
  | 8 Broken numbers | Done, passed |

- **Remaining, in order:** after `m4-aero` is merged, merge `main` into this branch; run all tests; repeat the measurements; rewrite `config/flightcontrol/F16_FLIGHT_CONTROL.md` (points 2-6; it still describes the old gain and no override).
- **Orchestrator's findings on resuming:**
  - The gain now leaves NASA's figure 62(d) from 43 kPa. NASA's graph holds 0.45 up to 56 kPa. The change only protects against a delay the simulator does not have, so NASA's value should be restored up to 56 kPa.
  - The deep stall test allows 10° per second of yaw. The new aerodynamics give 14-18, so this test will probably fail after `m4-aero` is merged. Set the limit from the new measurement and explain it.
- **For the reviewer:** the agent **loosened two test limits** in its last edits. Check that this is justified and does not hide a fault. Compare with `git diff a566eba..cc8b89a -- tests/flightcontrol`.
- **Coordination:** needs the aerodynamics merged first. Until this branch is merged, the aircraft cannot be steered on `main`.

## 3. Cockpit

ID `ab83b5158d108ba65` · branch `m4-cockpit` · folder `C:\dev\F22_worktrees\cockpit`

- **Files:** `src/f22sim/render/f16_cockpit`, `cockpit_demo.py`, `F16_COCKPIT.md`, `world.py`, `tests/render/test_f16_cockpit.py`; at the snapshot also a small edit in `f16_exterior.py`.
- **Completed and verified:** panels, dials and glancing at `af6ca5e` (656 tests, pictures seen). Reviewed once; one serious finding, the Mach dial, is fixed.
- **Current job, fitting it into the exterior:**
  1. Merge `main` and settle the conflicts in `world.py`. Keep the exterior's model choice and chase camera.
  2. Use `PILOT_EYE` from `f16_exterior.py` as the only eye position.
  3. Use `show_outside()` instead of hiding the node "shape". Remove its own nose, outer skin and rear deck.
  4. No gaps, overlaps or flicker. About 15° view down over the nose and 40–44° over the side.
  5. Check pictures in all directions, banked, inverted, and with moving surfaces.
  6. Give the HUD agent a clear place to attach to the glass, and document it.
  7. Show that the fault tests still work. 60 fps at 1080p.
- **State: finished, reviewed twice, merged as `730db01`.**
- **Known gaps:** the speed brakes cannot be seen when looking back; moving only the thin sill trim is not caught by a test; the wing join at BL 137.5 was not checked for dots.
- **Remaining:** nothing.
- **Coordination:** land, sky and the chase view must stay identical. The HUD (4.5) waits for this.

---

# Finished

All of these are merged into `main`, and the tests passed afterwards.

| Agent | ID | Files | Work done | Outstanding |
|---|---|---|---|---|
| Joystick (M1) | `aca52b43e1e3b4ae9` | `firmware`, `src/f22sim/input`, `tools`, `tests/input` | Firmware, USB reader, keyboard, fake joystick, monitor | **Never run on real hardware** |
| Physics (M2) | `a173319c22a1e7c8b` | `src/f22sim/physics`, `config/aircraft/f16_validation` | Motion, atmosphere, textbook F-16 | None known |
| Graphics (M3) | `a3d79a8aac828dd11` | `src/f22sim/render`, `tests/render` | World, first jet, cameras, demo | None known |
| Engine and performance (4.2) | `a996c566b12a43728` | `propulsion*`, `mass_properties.py`, `config/aircraft/f16/propulsion`, `tests/physics/performance` | F-16A engine, fuel, weight, comparison tool | Top speed at 40,000 ft 10% low, cause unknown |
| UI (4.5) | `ad6f0f6d9104bc8e4` | `src/f22sim/ui`, `tests/ui` | HUD, warnings, messages, guide | Ladder numbers blink briefly under the heading box |
| Exterior (4.4a) | `a1f162b605e953412` | `f16_exterior.py`, `f16_paint.py`, `skin.py`, `F16_EXTERIOR.md` | F-16A exterior; all review findings addressed | Gear doors, seat and pilot are simple estimates. The final fixes were not reviewed independently |

# Reviewers

They edit nothing. All have finished.

| Reviewed | ID | Result |
|---|---|---|
| M0 foundation | `a25eae14cbf40026a` | Findings fixed before contracts were frozen |
| M1 joystick | `a97e82cc10bf2f896` | Serious: lost sensor settings went unnoticed. Fixed |
| M2 physics | `ab512dbe8395afbe4` | Afterburner reporting and others. Fixed |
| M3 graphics | `a35ded7d31f9c763d` | Error flood, undetected shader failure. Fixed |
| Engine | `a3cad4ed4961fef21` | Overstated wording, test gaps. Fixed |
| Flight control, first | `a3cd96597aa9d4780` | Serious: wrong sign in spin prevention. Fixed |
| Flight control, second | `ad8bc7070f9841b2d` | Fine in normal flight; two false claims in the document. Fixed |
| Flight control, final (`92785dd`) | `ad8bc7070f9841b2d` | Nothing serious; four untested spots and guide corrections. Fixed |
| HUD | `a29574d103d58763f` | Serious: ladder numbers lost a digit. Fixed and rechecked |
| Connecting work (`089196a`) | `aa6b27491a6745af7` | Nothing serious; unclear joystick messages, crash view, test gaps. Fixed, the fixes not reviewed independently |
| Aerodynamics | `aa95c5f04b40d3902` | Nothing serious in the physics; weak tests. Fixed |
| Cockpit | `ab591268b5ea90771` | Serious: Mach dial unreadable. Fixed |
| Speed brake follow-up | `a18c13a17d9a5f754` | Serious: the brake hardly slowed the aircraft. Fixed |
| Cockpit fit | `aab71d8d34a6c160d` | Nothing serious; parts vanished for a moment. Fixed |
| Exterior | `a7de63f732cdc09d9` | Nothing serious alone; hollow body seen from the cockpit. Fixed |

# Not started yet

| Agent | Job | Waits for |
|---|---|---|
| Independent test pilot | 4.7 | The owner's go-ahead |
