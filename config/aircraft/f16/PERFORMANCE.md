# Engine, fuel, weight and performance of our F-16A

**In short:**

- **Thrust** follows published F-16 data up to Mach 1. From there to Mach 2 only full afterburner does. Dry thrust is worked out from other data, and idle thrust is held constant.
- **Fuel use** has been compared with one measurement in flight, 6 196 lb per hour. That is no independent proof, because we used it to set the formula. The other checks are against a specification table and a chart from a simulation.
- **Acceleration** is within 7% of a NASA simulation at the three points we compared: Mach 0.6, 0.7 and 0.8 at 15 000 ft.
- **Top speed** is close to the public figures: 4% high at sea level, 10% low at 40 000 ft.

The table below uses the aerodynamics described in [AERODYNAMICS.md](AERODYNAMICS.md), which include the extra drag near and above the speed of sound. Repeat it after any change:

`uv run python tests/physics/performance/compare.py`

The tool holds the aircraft still in imaginary moving air, like a wind tunnel, and calculates the rest. Nobody has to fly it.

## Ours against public figures

| | Ours | Public | Why they differ |
|---|---|---|---|
| Top speed, 40 000 ft, afterburner | Mach 1.84 | Mach 2.02 [1], 2.05 [2] | Unknown: thrust, drag or both. About 10% less drag at Mach 2 would close the gap, but a NASA model of the F-16A had slightly more drag than ours, not less (see "Faster than sound" in AERODYNAMICS.md) |
| Top speed, sea level, afterburner | Mach 1.25 | Mach 1.2 [2] | Agrees within the uncertainty. The real limit may also be one of strength, not thrust |
| Climb, sea level, afterburner | 60 600 ft/min, at Mach 0.90 | 50 000 ft/min [2] | A round number. The load behind the public figure is unknown |
| Acceleration, 15 000 ft, Mach 0.6 / 0.7 / 0.8 | 13.5 / 14.2 / 14.6 knots per second | 13.9 / 14.9 / 15.6 [3] | 3 to 6% low: too much drag or too little thrust in ours |
| Fastest turn while losing speed, 15 000 ft | 22.3° per second | about 19.4 [3] | This tool ignores the flight computer, which limits g as the angle of attack rises. With it flying, the author of the flight computer measured a peak of 19.7° per second at Mach 0.7 (12.7° sustained), at the weight used by [3] |
| Service ceiling | 59 300 ft, at Mach 0.95 | 50 000 ft or more [2] | The public figure is a round number |
| Range at 30 000 ft | 1530 nautical miles, internal fuel | 2200 [1] | Not comparable: the public one is a ferry range, normally flown with extra tanks |

The tool gives two top speeds: the one the aircraft can reach by speeding up in level flight, and the one it could hold if something else, such as a dive, got it there. They are equal here. The tool also marks any result that lies at the limit of its search.

Weights: 20 500 lb, the weight NASA used, except [3] at 20 048 lb and the range (average weight while burning a full tank). Figures from [1] and [2] do not state a weight, and [2] mostly describes the later F-16C.

We found no trustworthy public figure for these: 91 s from Mach 0.9 to 1.6 at 30 000 ft, 14.3° per second turn held at 15 000 ft (at Mach 0.90), 114 knots slowest speed at sea level, 10.3 glide ratio, 3.9 hours at most on internal fuel, 6.7 minutes in full afterburner at sea level.

1. NASA SP-468, *Quest for Performance*, table V: <https://ntrs.nasa.gov/citations/19850023776>
2. <https://aerospaceweb.org/aircraft/fighter/f16/>
3. NASA contractor report on fighter agility, 1994, figure 6.16, a simulation called "generic F-16A": <https://ntrs.nasa.gov/citations/19940014975>

## Where the engine data comes from

| Part | Source | Tag |
|---|---|---|
| Thrust, Mach 0.2 to 1, up to 50 000 ft | NASA TP-1538 | published |
| Thrust at Mach 0 | Stevens & Lewis textbook | published |
| Afterburner thrust, Mach 1.2 to 2 | A chart of installed F-16 thrust in [ICAS paper 286, 2008](https://icas.org/ICAS_ARCHIVE/ICAS2008/PAPERS/286.PDF), read by eye, about ±200 lb; see the limits below | published, but stored as estimated |
| Dry thrust, Mach 1.2 to 2 | Worked out from that chart and [NASA TP-1228](https://ntrs.nasa.gov/citations/19780015152) | estimated |
| Everything above 50 000 ft; idle above Mach 1 | Continued from the published values. Above 80 000 ft, thrust and fuel flow fall with the air pressure | estimated |
| Fuel flow on the ground | ICAS paper, table 1 | published |
| Fuel flow in flight | Our formula, set to match two flight points in the ICAS paper | estimated |
| Delay when changing power | NASA TP-1538 | published |
| 4 seconds for the afterburner to build up | [NASA TM-85902](https://ntrs.nasa.gov/citations/19840016520), a later F100 engine | estimated |

Limits of the afterburner chart (figure 4 of the ICAS paper):

- The paper's own engine model covers only speeds below Mach 1. The chart shows separate reference data, and the paper does not say how they were made.
- It has a second, higher set of lines called "Vmax Power", about 5% above ours at Mach 2 and 40 000 ft. We do not use it.
- Its lines end early at low height: about Mach 1.2 at sea level, 1.5 at 10 000 ft, 1.6 at 20 000 ft and 1.8 at 30 000 ft. Beyond that we hold the last value.
- As a result, near sea level from Mach 1.4 our dry thrust *rises* with height, for example from 10 400 lb at sea level to 10 900 lb at 10 000 ft. That is wrong, but the real aircraft does not fly that fast that low.

The three thrust files carry the tag *estimated* because a file can have only one tag. `tests/physics/performance/derive_engine_tables.py` holds the source numbers and every step.

Fuel flow checks, in pounds per hour:

| Situation | Ours | Published |
|---|---|---|
| Full dry power, sea level, standing | 10 577 | 10 577 |
| Full afterburner, sea level, standing | 51 732 | 51 733 |
| Full dry power, 30 000 ft, about Mach 0.95 | 6 206 | 6 196 (measured in flight; used to set the formula) |
| Full dry power, 20 000 ft, Mach 0.82 | 7 826 | about 7 600 (chart from a simulation; not used) |
| Full afterburner, 20 000 ft, Mach 0.82 | 33 028 | about 33 500 (chart from a simulation; used to set the formula) |

## Weight

| | Pounds | Tag |
|---|---|---|
| Empty | 15 586 | published: [NASA's F-16XL history](https://nasa.gov/wp-content/uploads/2015/06/elegance_in_flight.pdf) |
| Pilot, two small missiles, ammunition, oil | 1 400 | estimated |
| Internal fuel, full | 6 970 | published: aerospaceweb |
| Weight for which NASA gives the inertia | 20 500 | published: NASA TP-1538 |

With these numbers NASA's weight means half-full tanks. There our inertia equals NASA's exactly. Full tanks add 7 to 12% to it.

## Weaknesses

- **No numbers were adjusted to hit a top speed, climb or turn figure**, neither thrust nor drag.
- **Centre of gravity does not move as fuel burns.** We found no public F-16A data. On the related F-16XL it moved by 1.7% of the wing's mean chord.
- **Where the fuel sits** is a guess, so the change of inertia with fuel is too.
- **Sources disagree.** Older NASA test-chamber data suggest about 15% more afterburner fuel in flight than the ICAS chart. We followed the chart because it is for the F-16. It may describe a slightly newer version of the engine.
- **An engine without fuel gives no thrust, but no extra drag either.** A real one would add some, so our glide is a little too good.
- **The engine never fails or stalls**, and the afterburner always lights, even very high and slow.
- **The empty weight** varies by source: NASA SP-468 gives 14 567 lb for an early aircraft.
- **Air** follows the 1976 standard up to 32 km. There is no wind or turbulence yet. The reference aircraft in `f16_validation` uses the same air. Its files and expected values are unchanged. Up to 20 km it flies as before, apart from rounding in the last digits (about 1 part in 100 trillion), because the program now adds up the forces in another order. Above 20 km it flies slightly differently.
