# Does our physics give the right answers?

**Yes, where published answers exist.** We loaded public F-16 data and compared our results with those printed in a well-known textbook. They agree to 0.02% or better. This tests our *equations*. The F-22-inspired aircraft (M5) will use the same equations with our own estimated data, which this page says nothing about.

`uv run pytest tests/physics` repeats every comparison below.

## 1. One wild moment (textbook table 3.5-2)

The aircraft is banked 57° left, nose 57° up, turning on all axes, with every control deflected. How fast is everything changing?

| Quantity | Ours | Published | Difference |
|---|---|---|---|
| Speed (ft/s²) | −75.2367 | −75.23724 | 0.001% |
| Angle of attack (rad/s) | −0.881347 | −0.8813491 | 0.0002% |
| Sideslip (rad/s) | −0.475999 | −0.4759990 | under 0.0001% |
| Roll acceleration (rad/s²) | 12.62427 | 12.62679 | 0.020% |
| Pitch acceleration (rad/s²) | 0.964897 | 0.9649671 | 0.007% |
| Yaw acceleration (rad/s²) | 0.580916 | 0.5809759 | 0.010% |
| Attitude, position, climb, engine power | | | under 0.0001% |

The three accelerations differ because the textbook rounds its inertia constants. With its rounded constants, our roll acceleration becomes 12.62679.

## 2. Steady level flight (textbook table 3.6-3)

502 ft/s at sea level. Our trim finder worked these out by itself.

| Centre of gravity | Angle of attack (rad), ours / published | Throttle | Elevator (degrees) |
|---|---|---|---|
| 0.35, normal | 0.03691 / 0.03691 | 0.1385 / 0.1385 | −0.7588 / −0.7588 |
| 0.30, forward | 0.03936 / 0.03936 | 0.1485 / 0.1485 | −1.9305 / −1.931 |
| 0.38, rearward | 0.03544 / 0.03544 | 0.1325 / 0.1325 | −0.0559 / −0.0559 |

Two published 0.3 rad/s turns and a pull-up are also steady in our model, to the precision of the printed numbers.

## 3. The basics

| Check | Result | Limit |
|---|---|---|
| Air temperature, pressure and density, 0 to 20 km, against the U.S. Standard Atmosphere 1976 | within 0.005% | 0.1% |
| Falling for 10 s against the school formula | within 0.1 mm | 0.1 mm |
| Energy and rotation kept over 60 s of tumbling | within 1 part in a million | same |

## Where the numbers come from

- **Textbook:** Stevens, Lewis & Johnson, *Aircraft Control and Simulation*. We did not have the book. We used two public transcriptions of its tables: [Archimedes](https://pinetreelabs.github.io/archimedes/tutorials/f16/f16_01.html), which also gives the published results, and [AeroBench](https://github.com/stanleybak/AeroBenchVVPython). We took numbers from them, not program code. They may not be fully independent of each other.
- **Original source:** [NASA TP-1538](https://ntrs.nasa.gov/citations/19800005879) (1979). Claude read the numbers from images of the scanned pages.
- **Atmosphere:** [U.S. Standard Atmosphere 1976](https://ntrs.nasa.gov/citations/19770009539).

The transcriptions disagreed in 23 places. We settled them like this:

| Values | Used | Reason |
|---|---|---|
| Idle thrust, 10 000 ft, Mach 0.6 | −710 lb | Printed in NASA table VI |
| Two damping signs (Cxq at −5°, Cyr at 40°) | −0.110 and −0.493 | Recomputed from the NASA tables |
| 18 rolling moments at 15 to 25° | Archimedes values | They include a correction printed by NASA (the others do not), and match section 1 |
| Vertical force at 5° and 20° | −0.416 and −1.366 | Chosen because they make the published trims steady, so those trims do not independently check these two |

### What was checked against NASA, and what was not

`tests/physics/nasa_tp1538.toml` holds a second copy of the NASA numbers, read from the scans, so anyone can compare it with the report. Tests repeat these comparisons:

- **Thrust, 90 values:** ours in pounds agree with NASA's table in newtons to the last printed digit. The 18 values at Mach 0 are not in NASA's table and come from the textbook.
- **Damping, 108 values:** the textbook merged two NASA tables, wing flaps up and flaps down. For 54 values we compared directly, for 18 we added the two, and for 36 we blended them using a flap position that we partly fitted to the textbook. All agree within rounding, but those 36 are weaker evidence.

**Every other force and moment table rests on the transcriptions.** The published cases above use only a small part of the tables: when we changed each entry by 20% in turn, they noticed about one in seven (114 of 821). For the rest, a fingerprint test warns if a number is changed by accident. It cannot tell whether the original number was right.

### Licence of the transcriptions

Both transcription projects use the GPL-3.0 licence. We took only numbers from them, no program code, and those numbers originate in NASA's report and the textbook. Our own code uses the MIT licence. We are not lawyers: if you reuse these tables, judge this for yourself.

## Known limits

- **Low-speed data.** The wind tunnel did not test high speeds, so there is no extra drag near or above the speed of sound. Above about Mach 0.6 the results are doubtful, and top speed is far too high.
- **Range.** Tables cover angles of attack from −10 to 45° and sideslip to 30°. Beyond that a rough, mostly estimated shape takes over, so that a tumbling aircraft turns nose-first again. Spins are not realistic.
- **Very fast tumbling.** Inside the tables, turning faster than about 60° per second at low speed can briefly add energy that a real aircraft would not gain. The published formulas assume gentle rotation. We confirmed this and left the published data unchanged.
- **Estimated, not published:** fuel use, how much of the mass is fuel, and the low-fuel, ground and negative-g warning limits. The weight distribution does not change as fuel burns.
- **Simplified by the textbook:** leading-edge flaps move by an assumed schedule and are built into the tables.
- **No ground until M6.** Below altitude 0 the aircraft flies on in sea-level air.
- **Not flyable by hand for long.** Like the real F-16, it needs a flight computer (M4) to stay stable.

## Speed

20 000 steps on the owner's laptop: typically 0.13 ms per step, and 99% below 0.35 ms (rarely, one step took up to 85 ms), while other programs were running. The target was 1.5 ms. Repeat with `uv run python tests/physics/measure_speed.py`.
