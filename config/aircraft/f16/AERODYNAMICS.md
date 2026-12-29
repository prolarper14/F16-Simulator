# How the air pushes on our F-16A

**In short:**

- **Slow flight is measured.** The numbers are NASA's wind-tunnel tables for the F-16, and we checked every one against the printed report.
- **Fast flight is estimated.** No complete public F-16 data exist above about Mach 0.6. We correct NASA's tables with pieces from other public reports.
- **Nothing was adjusted to hit a performance figure** such as top speed.

## How it works

NASA put a scale model of the F-16 in a wind tunnel and measured the push of the air at angles of attack (nose above the airflow) from -20 to 90 degrees, and sideslip up to 30 degrees to each side. The program looks up these tables and adds:

- the tail, ailerons and rudder;
- the **leading-edge flap**, a flap on the front of the wing that moves by itself and helps at high angles;
- the speed brake;
- damping, the air's resistance to turning;
- a **sideways push at high angles of attack**, which turns the nose left even when the aircraft flies straight;
- NASA's own small corrections, including the one that makes the **deep stall** possible.

The tables are in the `aero` folder with NASA's signs and units. Every file names its source and carries a tag. The files starting with `mach_` hold our corrections for fast flight. Each can be switched off under `[mach_effects]` in `aircraft.toml`. Up to Mach 0.2 they do nothing, so the result is exactly NASA's.

## Where the numbers come from

| Part | Source | Tag |
|---|---|---|
| All tables without `mach_`; flap schedule; limits and speeds of tail, ailerons, rudder and flap | NASA TP-1538 [1] | published |
| Speed brake: 60 degrees fully open / how fast it moves | [1] / a guess | published / estimated |
| Speed brake: pitching moment with the tail nose-down; sideways push at high angles | [1] figures 47 and 45, read from the charts | published |
| Speed brake: drag, and no lift | Area from the drawing in [1], drag of plates from [10], and reasoning | estimated |
| Lift at higher speed (`mach_cz`) | Slopes from [2], [3], [4], [5] | estimated |
| Drag at higher speed (`mach_cx`) | YF-16 flight measurements at Mach 0.9, 1.2 and 1.6 [6]; trend above that from [3] | estimated |
| Balance, stability, tail, aileron and rudder strength at higher speed | [5] up to Mach 0.9, [4] at 1.6, [2] and [3] | estimated |
| Beyond 90 or below -20 degrees | A simple shape that turns nose-first | mostly estimated |

The digital copy came from the [University of Minnesota's F-16 simulation](https://dept.aem.umn.edu/~balas/darpa_sec/SEC.Software.html) (R. S. Russell, 2003). **It states no licence.** We took only the numbers, which are NASA's, a US government work, and none of its program code.

## How it was checked

- **All 13 034 entries of the large tables** were compared with the scanned pages. A program read 12 423 of them as the same number. The other 611 were compared by eye, and all matched.
- **The small tables** were read by eye first and then compared. In four damping tables the digital copy differed from NASA's report in 41 places at high angles. We use NASA's printed values.
- **NASA had removed a small left-right difference** at zero sideslip from its printed tables. The digital copy still had it. We follow NASA, so the aircraft flies straight. At other sideslip angles left and right still differ a little, as measured.
- **A second version of NASA's equations**, written separately, gives the same six results as ours in random situations. It is an automatic test, `tests/physics/test_f16_build_up.py`.

| Compared with | Ours | Published |
|---|---|---|
| Lift, 5 to 40 degrees | within 0.02 | [1] figure 9 |
| Pitching moment, 0 to 90 degrees | within 0.016 | [1] figure 10 |
| Deep stall, tail fully nose-down | balances at 59 degrees | about 60 [1] |
| Side-to-side wobble (Dutch roll) at 5 / 10 / 15 degrees | 2.7 / 3.1 / 3.2 s | 2.7 / 3.1 / 3.1 s [1] |
| Angle of attack in level flight, 12 cases, Mach 0.4 to 0.9 | within 0.7 degrees | [5], another F-16 simulation |

The last row is only partly independent, because [5] also helped to set our corrections. [PERFORMANCE.md](PERFORMANCE.md) compares speed, climb and turning.

### Speed brake

**NASA's table for the speed brake is not about the brake alone.** It looked odd: at 0 degrees it gives a lift of 0.39 but a drag of only 0.01, from plates at the tail. With it, opening the brake hardly slowed our aircraft. Its pitching moment shows why. At all 14 angles it equals, within 0.003, the difference between two curves in NASA's figure 47: the normal aircraft, and the **recovery setting** for a deep stall. That setting is the brake open, the trailing-edge flaps down 20 degrees and the leading-edge flap up, all together. The large lift fits trailing-edge flaps, which make lift. NASA does not say this, so it is our conclusion.

NASA's numbers are unchanged in `recovery_setting.csv`. `speed_brake_fraction = 0` in `aircraft.toml` brings them back. Normally we use:

- **Drag:** the area of the four plates (14.1 square feet, measured from NASA's drawing), as seen from the front at 60 degrees, times the drag of such a plate measured by NACA [10], times 0.63 for slowed air (explained below). This gives 0.030 at low speed, 0.036 at Mach 0.9 and 0.041 from Mach 1.1. Above Mach 1.3 we hold the last value.
- **Lift:** none, because the plates open equally up and down. An F-14 with a similar brake showed little change [8]: even a small loss at Mach 0.9. Its brake was open only 20 degrees, and only the rear of the model was measured.
- **Pitching moment:** figure 47 with the tail fully nose-down, for example -0.025 at 55 degrees. None with the tail at 0 or nose-up, and a straight line in between, which is a guess. The F-14 showed almost none either.

**Is 60 degrees the opening of each plate, or of the pair together?** Of each plate. NASA does not say, and its drawing shows the brake closed. So we measured angles on open photographs taken almost exactly from the side. In the first three, the front edge of the fin measures 42 to 43 degrees, and is really 42.5, so the view needs no correction. We did not check the other six this way.

| Photographs | Upper plate | Lower plate | Between the plates |
|---|---|---|---|
| Rolling after landing, nose wheel down: 3 photos [12] | 51 to 55 degrees | 56 to 60 degrees | 111 to 112 degrees |
| Landing, wheels out, nose still high: 6 photos [13] | 35 to 41 degrees | hidden or unclear | |

Angles are measured from the line where the fin meets the fuselage, about +-3 degrees. The closed plates need not be parallel to that line, which may explain why the two plates differ. If 60 degrees were the total, the first group could not show 111. The second group shows that the brake opens less with the wheels out. We do not model that. We found no usable photograph with the wheels up and the brake open.

**How sure is the drag?** Not very: it lies between about 0.02 and 0.04 at low speed.

- **Plates in undisturbed air** would give 0.048. (At 30 degrees each it would be 0.017, but the photographs rule that out.)
- **NASA's recovery setting leaves less.** Without the effect of the leading-edge flap, 0.039 remains at 0 degrees for the brake *and* the trailing-edge flaps.
- **The flaps need part of that.** With the setting, lift rises from 0.10 to 0.41. For a wing of this shape, that costs at least 0.017 in drag, by the standard formula. About 0.02 remains for the brake. It may be more, because the flaps also change the flow at the tail, and NASA measured this with the tail at 25 degrees.
- **Slowed air is the likely reason.** The plates stand behind the wing, against the fuselage and beside the tail, where the air is already slowed and disturbed. NACA's plate stood in clean air. We found no measurement of this for the F-16.

So we chose 0.030, the middle of the range. `speed_brake_slowed_air_fraction` = 0.63 in `aircraft.toml` does this. It is an estimate that covers everything the plate test leaves out, not a measured air speed. We use the same factor at every Mach number, which is a guess. Other fighters: about 0.05 at Mach 1.6 [9] with a brake opened to 50 degrees, and about 0.02 from smaller belly brakes alone [11]. The brake of [9] sits under the belly, ahead of the balance point, and lifted the nose by 0.08 to 0.10. It is no guide to our pitching moment.

**What it does in flight.** Level flight by the flight computer, about 9 300 kg, standard air. The throttle stays where it was. The brake opens at time 0 and is fully open after about 2 seconds. Slowing down is in m/s2.

| Start | Throttle | Just fully open | Mean over 10 s | The same, brake closed | Mach after 10 s |
|---|---|---|---|---|---|
| Mach 0.44, sea level | for level flight | 1.2 | 1.0 | 0 | 0.41 |
| Mach 0.82, 9 km | for level flight | 1.4 | 1.2 | 0 | 0.78 |
| Mach 0.90, sea level | for level flight | 5.5 | 4.0 | 0 | 0.78 |
| Mach 1.27, 3 km | full afterburner | 7.2 | 5.0 | speeds up by 1.7, mean 1.5 | 1.12 |
| Mach 1.63, 9 km | full afterburner | 5.8 | 4.4 | speeds up by 0.7 | 1.48 |

The mean is lower because it includes the opening, and because drag falls quickly as the aircraft slows. With afterburner, the brake's own share is the sum of both columns: 8.8 at Mach 1.27, just fully open.

### Deep stall

**With the brake alone, a balance point near 60 degrees remains**, as NASA says: it would not "be always effective". In our test flights the brake still ended all 9 deep stalls with the centre of gravity at its normal place (0.35 of the chord). With it further back, at 0.375, it ended only 1 of 18.

**The sideways push** comes from figure 45. NASA left it out of its tables but flew its simulator both with and without it. It is largest between 55 and 60 degrees, where it turns the nose left. We follow the measured direction. Another aircraft could turn the other way. We use 0 up to 25 degrees, so that ordinary flight does not change, and NASA's values from 30. Figure 45 is not quite 0 below that: at 20 degrees it shows a small push to the right (0.0045), which we drop, because NASA calls it small enough to ignore. `asymmetry_fraction` in `aircraft.toml` switches the push off. In our deep stalls the aircraft now turns left at 14 to 18 degrees per second; NASA reports about 20.

### Faster than sound

NASA also tested an F-16A model at Mach 1.6 to 2.16 [7]. We did not use this report to make our numbers, so it is an independent check. We read its charts (figure 3) by eye:

| | Mach | Ours | NASA's model [7] |
|---|---|---|---|
| Drag at zero lift | 1.6 / 1.8 / 2.0 | 0.0460 / 0.0451 / 0.0439 | 0.0485 / 0.0475 / 0.0465 |
| Lift gained per degree, 0 to 4 degrees | 1.6 / 1.8 / 2.0 | 0.068 / 0.058 / 0.052 | 0.068 / 0.058 / 0.051 |
| Change of pitching moment with lift, 0 to 8 degrees | 1.6 / 1.8 / 2.0 | -0.21 / -0.21 / -0.21 | -0.22 / -0.22 / -0.21 |

- **Lift and balance agree.**
- **NASA's model has 5 to 6% more drag than ours**, by nearly the same amount at each speed. A small model has more skin friction than a real aircraft, and the report gives no correction for that. This one also carried two small missiles and had no fins under the tail. So the report does not show whether our drag is too high or too low.

## Weaknesses

- **Between Mach 0.9 and 1.2** the shape of the drag rise and the shift of the balance point are guesses between measured ends.
- **Fast flight at high angles** (above about 8 degrees) has almost no data behind it.
- **Sources differ.** At Mach 0.9 the reports disagree by up to 25% about lift. We took a value in between. Report [3] is about the later F-16C, [5] about a modified F-16, and [4] about one with extra fins. [2] and [6] are about early versions.
- **At Mach 1.6** the ailerons and rudder are very weak. That rests on a single flight condition in [4].
- **Top speed at 40 000 ft** is Mach 1.84, not about 2.05, and we do not know why. It may be drag, thrust or both. NASA's model [7] gives no sign that our drag is too high.
- **Rolling caused by sideslip** at Mach 0.7 to 0.9 near sea level is 38 to 55% stronger than in [5].
- **Aileron and rudder strength** depends on the pressure of the airflow, because that pressure twists the wing and fin. Our numbers end at 1 200 pounds per square foot and stay constant above it. At sea level that is reached at about Mach 0.9, and Mach 1.2 gives about 2 130. So very fast and very low, the ailerons and rudder are probably too strong.
- **One small NASA table is left out:** an extra yawing moment from the ailerons, on printed page 81 of [1]. It is 0.0001, 0.00008, 0.00016 and 0.0001 at 0, 5, 10 and 15 degrees, and zero elsewhere. NASA's own printed equations do not use it, and its unit is not stated. If it is per degree of aileron, it equals 15 to 36% of the yaw the ailerons cause with the leading-edge flap down, and 20 to 57% with it up.
- **The speed brake** rests on an estimate at every speed: its drag (0.02 to 0.04 at low speed, we use 0.030), no lift, and how its pitching moment depends on the tail. The real brake opens less with the wheels out; ours does not.
- **The sideways push** was measured at low speed. We use it at every speed.
- **The tail** needs about 1.3 degrees less nose-up angle in level flight than in [5], and 2.1 degrees less at Mach 0.9. That aircraft carries missiles and is heavier.
- **Up to Mach 0.2** we use small-model data. A full-size aircraft has slightly different drag.
- **Not included:** landing gear, ground effect, missiles and tanks under the wings, and buffeting.
- **Ailerons and tail halves** always move together, four to one, because NASA measured them that way. A separate request for the tail halves is ignored.

## Sources

1. NASA TP-1538, 1979: <https://ntrs.nasa.gov/citations/19800005879>
2. NASA CR-158922, 1978, early F-16 models: <https://ntrs.nasa.gov/citations/19790003895>
3. NASA TP-3355, 1993, F-16C model, Mach 1.6 to 2.16: <https://ntrs.nasa.gov/citations/19930022544>
4. F. Barfield, thesis AFIT/GE/EE/83S-4, 1983: <https://archive.org/details/DTIC_ADA135870>
5. D. J. Reynolds, thesis AFIT/GE/ENG/93D-34, 1993: <https://archive.org/details/DTIC_ADA274057>
6. Webb, Kent and Webb, AGARD CP-242, 1977, as shown in <https://archive.aoe.vt.edu/mason/Mason_f/F16S04.pdf>, page 8
7. NASA TP-1175, 1978, F-16A model, Mach 1.6 to 2.16: <https://ntrs.nasa.gov/citations/19780014085>
8. NASA TM-83250, 1982, F-14 model: <https://ntrs.nasa.gov/citations/19820011307>
9. NASA TN D-4773, 1968, variable-sweep fighter model, Mach 1.6 to 2.5: <https://ntrs.nasa.gov/citations/19680024197>
10. A. R. Vick, NACA RM L57J23a, 1958, drag of speed brakes, Mach 0.2 to 1.3: <https://ntrs.nasa.gov/citations/19930090297>
11. NASA TM X-188, 1959, swept-wing fighter model: <https://ntrs.nasa.gov/citations/19980235623>
12. Photographs on Wikimedia Commons, Dutch F-16AM: [J-868](https://commons.wikimedia.org/wiki/File:Luchtmachtdagen_2011_Royal_Netherlands_Air_Force_%286188237341%29.jpg), [J-509](https://commons.wikimedia.org/wiki/File:Luchtmachtdagen_2011_Royal_Netherlands_Air_Force_%286188238795%29.jpg), [J-015](https://commons.wikimedia.org/wiki/File:F-16_%285089461313%29.jpg)
13. The same: [93-0550](https://commons.wikimedia.org/wiki/File:230307-F-WE075-1094_-_Aircraft_arrive_for_Red_Flag-Nellis_23-2,_7_Mar,_2023.jpg), [94-0049](https://commons.wikimedia.org/wiki/File:230308-F-UT528-1007_-_Aircraft_arrive_for_Red_Flag-Nellis_23-2,_7_Mar,_2023.jpg), [86-0365](https://commons.wikimedia.org/wiki/File:A_U.S._Air_Force_F-16_Fighting_Falcon_assigned_to_the_64th_Aggressor_Squadron_lands_at_Nellis_Air_Force_Base,_Nevada,_April_2,_2026.jpg), [90-0822](https://commons.wikimedia.org/wiki/File:Col_Davidson_conducts_his_final_flight_as_the_35th_Fighter_Wing_commander_%289821529%29.jpg), [Norwegian 293](https://commons.wikimedia.org/wiki/File:F-16_293_Turku_Airshow_2015_02.JPG), [Dutch J-060](https://commons.wikimedia.org/wiki/File:J-060_%287859048198%29.jpg)

Reports 4 and 5 are marked "approved for public release; distribution unlimited".
