# F-22-inspired flight simulator

A desktop 3D flight simulator flown with a homemade Arduino and MPU9250 joystick, with keyboard thrust. The Arduino only reads the stick; the PC runs the simulation.

**Status:** M4 First flight. You fly a realistic early F-16A with the joystick or the arrow keys, starting in the air. The [HUD guide](src/f22sim/ui/F16_HUD.md) explains the green symbols in the cockpit. The runway and landing come later. To build and test the joystick, follow the [joystick guide](firmware/joystick/README.md); it has not been tested on the real hardware yet.

## Run it
You need [uv](https://docs.astral.sh/uv/). In a terminal in this folder:

```powershell
uv run f22sim        # start the simulator
uv run python -m f22sim.render.demo   # watch a two-minute scripted flight
uv run pytest        # run the automatic tests
uv run ruff check    # check code style
```

The first run downloads Python packages. Settings are in the `config` folder.

## Controls
Hold the joystick still while it calibrates at the start. Without a joystick, the arrow keys steer.

| Key | Action |
|---|---|
| Joystick or arrow keys | Pitch and roll. Pull back or press Down to raise the nose |
| Shift / Ctrl | More / less throttle |
| B | Afterburner on or off; needs 100% throttle |
| Space | Speed brake open or closed |
| Q / E | Rudder left / right |
| V | Change between the outside and cockpit view |
| A / D / S / W | Hold to look left / right / down / back in the cockpit |
| C | Make the joystick's present position its centre |
| P / R / Esc | Pause / start again / quit |
| O | Hold to rock out of a deep stall, explained below |

**After a pull, push the nose back down.** Letting go of the stick does not level the aircraft: in a climb the nose keeps rising by itself. If you do nothing, it runs out of speed and tumbles. This is how the real flight computer works too.

**Deep stall:** pulling hard at very low speed can leave the aircraft falling flat, with the nose stuck high and no answer to the stick. Hold O and start by pulling. Then push when the nose falls against the horizon and pull when it rises, so each swing grows until the nose drops. Let go of O and regain speed. Real F-16 pilots do the same with the manual pitch override switch.

## Documents
1. [Project architecture](docs/PROJECT_ARCHITECTURE.md): how it is designed, and why
2. [Development roadmap](docs/DEVELOPMENT_ROADMAP.md): milestones, tasks and acceptance checks
3. [Agent responsibilities](docs/AGENT_RESPONSIBILITIES.md): who builds what, and how work is merged

## About realism
The F-16A uses public NASA wind tunnel data and NASA's published description of the flight control system. Gaps are filled with estimates, which are labelled as such. These reports explain the sources, compare the result with public figures and list the weaknesses: [aerodynamics](config/aircraft/f16/AERODYNAMICS.md), [performance](config/aircraft/f16/PERFORMANCE.md) and [flight control](config/flightcontrol/F16_FLIGHT_CONTROL.md).

Real F-22 aerodynamic data is not public, so the later F-22-inspired aircraft will rely on estimates.

## Licence
The code is under the [MIT licence](LICENSE). The aircraft data comes from NASA reports, a textbook and other public sources, which are named in the reports above; the MIT licence does not cover rights that others may hold in it. [VALIDATION.md](config/aircraft/f16_validation/VALIDATION.md) describes one open question.

This is a hobby project. It is not connected to or approved by the makers or users of the F-16 or F-22, and it is not for real flight training.
