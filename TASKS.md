# Tasks

**Checked on 25 December 2026, after merging the HUD: `main` at `9ed4e6c`, 1302 tests pass.** What is happening now: [CURRENT_SESSION.md](CURRENT_SESSION.md). Numbers match [docs/DEVELOPMENT_ROADMAP.md](docs/DEVELOPMENT_ROADMAP.md), which also holds the acceptance checks. Letters such as 4.1b are follow-ups.

Priority: **P1** needed for the first real flight, **P2** needed to finish M4, **P3** later.

A task counts as completed only when it is merged into `main` and the tests passed there.

## Completed

| ID | Task | Merged as |
|---|---|---|
| 0.1–0.5 | Foundation: contracts, settings, main loop, import rules | `d2049f7` |
| 1.1–1.7 | Joystick, keyboard, firmware, tools (software only; see 1.8) | `0d181c1` |
| 2.1–2.6 | Physics core and textbook F-16 | `67a69f7` |
| 3.1–3.5 | World, first jet, cameras, scripted flight | `5fb2d60` |
| 4.2 | F-16A engine, fuel, weight, comparison with public figures | `5e54ee0` |
| 4.1 | F-16A aerodynamics from NASA data | `a2aa568` |
| 4.1b, 4.1c | Speed brake and deep stall aerodynamics, reviewed | `371fb0c` |
| 4.4a | F-16A exterior and closer chase camera | `81c82f9` |
| 4.4b, 4.4c | F-16A cockpit fitted into the exterior, reviewed | `af9431e` |
| 4.3, 4.3b, 4.3c | F-16 flight computer with pitch override, reviewed | `a2b6b77`, corrections in `aaaf325` |
| 4.5 | HUD on the glass, stick and stall warnings, reviewed | `9ed4e6c` |
| 4.6a | Keys for speed brake, glancing and pitch override | `3aa9636`, `2f4ecc0` |
| 4.6b | Everything connected; integration tests, reviewed | `aaaf325` |
| 4.6c | 10-minute run in a visible window | Script only, no code change; run on `aaaf325` |
| 4.8 | `README.md` and roadmap updated | `aaaf325` |

## Currently in progress

Nothing.

## Not started

| ID | Task | Priority | Needs | Role |
|---|---|---|---|---|
| 4.7 | Independent test flights against published F-16 behaviour | P2 | – | Reviewer |
| 4.9 | Remove merged folders with `git worktree remove` | P3 | – | Orchestrator |
| 5.x | F-22-inspired aircraft | P3 | M4 | Several |
| 6.x | Runway, landing gear, crashes | P3 | M5 | Several |
| 7.x | Menus, sound, packaged program, user guide | P3 | M6 | Several |

## Blocked

| ID | Task | Priority | Waiting for |
|---|---|---|---|
| 1.8 | Test the real joystick: follow [firmware/joystick/README.md](firmware/joystick/README.md) | P1 | **The owner:** only you have the hardware. It can be done now |
| 2.7 | Read [VALIDATION.md](config/aircraft/f16_validation/VALIDATION.md) and ask about anything unclear | P3 | **The owner** |
| 4.10 | First real flight and feedback | P1 | **The owner.** Ready now; the arrow keys work without a joystick |

## Order

```
4.10 owner flies (ready now)
4.7 independent test flights (ready, needs the owner's go-ahead)
```
