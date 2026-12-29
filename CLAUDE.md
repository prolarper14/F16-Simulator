# Rules for agents

F-22-inspired flight simulator: Python 3.12, Panda3D, NumPy, pyserial; Arduino Uno joystick firmware.

**Current stage: M4 (realistic F-16A).** Contracts are frozen: change them only through a change request.

Read before working:
- `docs/PROJECT_ARCHITECTURE.md`: modules, contracts, conventions
- `docs/DEVELOPMENT_ROADMAP.md`: your tasks and acceptance checks
- `docs/AGENT_RESPONSIBILITIES.md`: file ownership and workflow

## Must follow
- Edit only paths your role owns. For anything shared, send a change request to the orchestrator.
- Modules import only `f22sim.contracts`. Only `app` imports other modules. Only `render`, `ui` and `app` may use Panda3D.
- SI units and radians inside; put units in names (`altitude_m`).
- Body axes: x forward, y right, z down. World: north-east-down. Quaternions: `(w, x, y, z)`, body to world.
- Positive: nose up, right wing down, nose right.
- Label every physical constant with its source, or as `estimated` or `tuned`. Never invent a citation.
- Never edit the owner's original `Flight Computer` project.
- Do not push or publish anything without the owner's permission.
- Use `time.perf_counter()`, not `time.monotonic()`.
- Replace your module's `stub.py`, but keep its `create_...` function signature.

## Commands
- `uv sync`: install dependencies
- `uv run pytest`: run tests
- `uv run ruff check` and `uv run ruff format`: check and tidy style
- `uv run f22sim`: start the simulator

The owner is new to multi-agent development: explain decisions in plain language.
