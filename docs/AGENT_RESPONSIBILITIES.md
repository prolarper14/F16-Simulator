# Agent responsibilities

Status: **approved 2026-12-24.** Modules and contracts are defined in [PROJECT_ARCHITECTURE.md](PROJECT_ARCHITECTURE.md); task numbers in [DEVELOPMENT_ROADMAP.md](DEVELOPMENT_ROADMAP.md).

## 1. Multi-agent development for beginners

An **agent** is a separate Claude working on one job. It does not see your conversation or other agents' work, so it knows only what its written brief and the repository tell it. That is why this project invests in documents and contracts first.

You talk to the **orchestrator** (the main Claude session). It writes the briefs, starts the agents, checks their work, merges it, and reports to you.

### Git words
| Word | Meaning |
|---|---|
| Commit | A saved snapshot of the project |
| Branch | A separate line of commits; work there does not affect `main` |
| `main` | The branch that must always work |
| Merge | Bringing a branch's commits into another branch |
| Worktree | An extra folder showing a different branch of the same repository |

### Why worktrees?
Two agents working in one folder would overwrite each other's files and see each other's half-finished code. Worktrees give each one a folder of its own, while sharing one Git history:

```
C:\dev\F22_simulator\             main           (orchestrator)
C:\dev\F22_worktrees\joystick\    m1-joystick    (Joystick agent)
C:\dev\F22_worktrees\physics\     m2-physics     (Physics agent)
C:\dev\F22_worktrees\graphics\    m3-graphics    (Graphics agent)
```

The orchestrator runs the commands, but here is what they look like:

```powershell
git worktree add ..\F22_worktrees\physics -b m2-physics   # create folder and branch
git worktree list                                         # see them all
git worktree remove ..\F22_worktrees\physics              # remove after merging
```

Remove worktrees with Git, not File Explorer, so Git's records stay correct.

## 2. Who owns what

Only the owner edits a path. Everyone may read everything.

| Role | Owns | Active in |
|---|---|---|
| Orchestrator | `src/f22sim/contracts`, `src/f22sim/config`, `src/f22sim/app`, `docs`, all files in the root folder, `config/*.toml`, `tests/contracts`, `tests/config`, `tests/app`, `tests/integration` | All |
| Joystick | `firmware`, `src/f22sim/input`, `tools`, `tests/input` | M1, M6, M7 |
| Physics | `src/f22sim/physics`, `config/aircraft`, `tests/physics` | M2, M5, M6, M7 |
| Flight control | `src/f22sim/flightcontrol`, `config/flightcontrol`, `tests/flightcontrol` | M4, M5, M6, M7 |
| Graphics | `src/f22sim/render`, `assets`, `tests/render` | M3, M5, M6, M7 |
| UI | `src/f22sim/ui`, `tests/ui` | M4, M5, M6, M7 |
| Reviewer | Nothing; read-only | Every merge |
| Owner (you) | Decisions, hardware tests, flying | Every milestone |

M0 creates stubs inside every module. Ownership passes to the roles above once M0 is merged.

## 3. Rules for every agent

1. Work only in your assigned worktree and branch.
2. Edit only the paths you own.
3. Import only what the module rules allow.
4. Do not change contracts, dependencies or shared settings. Send a change request.
5. Add tests with the code. Tests must never open a real serial port. Never weaken or skip a test to make it pass.
6. Report failures and unfinished work plainly.
7. Commit on your branch. Do not merge, push, or change `main`.
8. Never modify the owner's original `Flight Computer` project.
9. Mark every physical constant with its source, or as `estimated` or `tuned`.
10. Use only original or openly licensed assets, and record the licence.

### Change requests
An agent that needs a shared file changed includes this in its report:

```
CHANGE REQUEST
What:     the exact change
Why:      what cannot be done without it
Affects:  modules that use it
Until then: how I am continuing meanwhile
```

The orchestrator decides, makes the change on `main`, and has every active branch update from `main`. Changes that alter behaviour you approved come to you first.

## 4. How work flows

1. **Brief:** the orchestrator creates a worktree and gives the agent its brief.
2. **Build:** the agent writes code and tests, commits, and reports.
3. **Check:** the orchestrator updates the branch from `main`, runs all checks, and confirms that only owned files changed.
4. **Review:** the Reviewer reads the changes against the contracts and acceptance checks.
5. **Fix:** problems go back to the same agent.
6. **Merge:** one branch at a time, with all checks repeated on `main` afterwards.
7. **Report:** you get a short summary and something to try.

**Limits:** at most three agents at once, to suit 8 GB of RAM and keep progress easy to follow.

### Merge checklist
- [ ] `uv run pytest` and `uv run ruff check` pass
- [ ] Only owned paths changed
- [ ] The milestone's acceptance checks are met, or gaps are listed
- [ ] The Reviewer has no unresolved serious findings
- [ ] Documentation matches the behaviour

## 5. Agent briefs

Every brief starts with this common part:

> You are the **[role]** agent for the F-22-inspired flight simulator. Work only in **[worktree]** on branch **[branch]**. First read `CLAUDE.md`, `docs/PROJECT_ARCHITECTURE.md`, your milestone in `docs/DEVELOPMENT_ROADMAP.md`, and sections 2 and 3 of `docs/AGENT_RESPONSIBILITIES.md`. Complete tasks **[IDs]**. Finish with a report: what works, test results, measurements, known problems, and change requests.

### Joystick (M1)
> Build `input`, the tools and the joystick firmware. Implement the USB message and tilt mapping exactly as in architecture section 7. Take the IMU code from the owner's `1_BENCH_Flight_Computer.ino` (path supplied by the orchestrator): copy it, never edit it. The serial thread must never block the main loop and must survive unplugging. You have no hardware, so test with the fake joystick, and write short steps for the owner's hardware test. Do not claim the firmware works on real hardware.

### Physics (M2)
> Build `physics` with the F-16 validation model. Follow the conventions in architecture section 4 exactly, and convert table signs only when loading. Find the published data and a check case, cite them, and do not invent values: if a number cannot be found, say so. No Panda3D. Measure the time per step on this laptop and report it even if it misses the target.

### Graphics (M3)
> Build `render`: axis conversion, floating origin, world, aircraft, cameras, and a scripted path. The target is Intel UHD graphics, so prefer simple geometry and measure the frame rate. The aircraft is original, low-poly and F-22-inspired, with separately movable tails, ailerons, flaperons, rudders and nozzles. Keep all axis conversion in `render/frames.py` and test it.

### Flight control (M4, then M5)
> Build `flightcontrol`. In M4, provide basic stability and a comfortable stick response for the F-16 data. In M5, provide the full fly-by-wire in architecture section 8. Use only `PilotCommand` and `SimSnapshot`. Handle actuator saturation so that control recovers promptly. In tests, use a simple aircraft model of your own; tests with the real physics belong to the orchestrator.

### UI (M4, then M5–M7)
> Build `ui`: first the HUD, later menus. Read only `SimSnapshot` and `PilotCommand`, and convert to knots, feet and degrees here. Use an original layout that stays readable against bright sky and dark ground. Stick problems and warnings must be obvious.

### Reviewer (every merge)
> Review branch **[branch]** against `main`. Do not edit anything. Check correctness first: signs, units, axis conversions, threading, and contract compliance. Then check ownership, missing tests, and claims in the report that the evidence does not support. For each finding give the file, line, consequence and severity. Say clearly if you find nothing serious.

## 6. What needs your decision

The orchestrator handles routine choices and tells you about them. It asks you before:
- changing the architecture, the scope, or how something you approved behaves
- adding a major dependency
- publishing anything online, including to GitHub
- deleting work that has not been merged
- moving to the next milestone while an owner check has failed
