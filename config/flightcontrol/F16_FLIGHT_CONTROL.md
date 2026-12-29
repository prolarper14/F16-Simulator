# How the F-16's flight computer works here

The F-16 is built slightly unstable, which makes it agile but impossible to fly by hand. Its stick is not connected to the control surfaces. It tells a computer what you want, and the computer moves the surfaces. We copied that computer from a public NASA report, [TP-1538 (1979), appendix A](https://ntrs.nasa.gov/citations/19800005879), which prints its complete diagrams.

## What you ask for, and what the computer does

| You move | You ask for | The computer also |
|---|---|---|
| Stick back or forward | More or less g: up to 9 g in total, down to -3 g (0 g when slow) | Holds the aircraft stable, and takes g away as the angle of attack (alpha) passes 15°, so that you stop near 25° |
| Stick sideways | A roll speed. Full stick asks for 308° per second | Allows less when slow, at high alpha, or when the tail is busy, because fast rolls push the nose up |
| Q and E | Rudder, up to 30° | Damps swinging, adds rudder in rolls so that the nose does not slide sideways, and fades your rudder out at high alpha and in fast rolls |
| Space, press once to open and again to close | Speed brake, 60° | Keeps the g within 0.05 of what it was |
| O, held | Direct control of the tail, only in a deep stall (see below) | Fades it in and out within a quarter of a second |
| Nothing | 1 g and no roll | Holds the present path |

Also automatic:
- **Leading-edge flaps** on the wing droop as alpha rises.
- **Differential tail:** the two tail halves help the ailerons roll, 1° for every 4°.
- **Spin prevention:** above 29° alpha the computer ignores your roll input and uses the ailerons and rudder to stop the spin.

**Hands off is not an autopilot.** As in the real aircraft, 1 g keeps you level only if you start level. In a bank the nose slowly drops; in a climb the nose slowly keeps rising.

**Full stick is full command.** The real stick measures force, so we scaled NASA's force graphs to our -1 to 1. Both are gentle near the centre: half stick sideways asks for only 55° per second. That is why `curve` in `config/controls.toml` is 0; a higher value makes the joystick gentler still.

## Deep stall: how to get out

If you run out of speed with the nose high, the aircraft can get stuck falling flat at about 60° alpha, turning slowly left. The computer already holds the tail fully nose-down, and that is not enough. Your stick does nothing. NASA found the same trap in its F-16 simulator.

1. Throttle to idle.
2. **Hold O.** The stick now moves the tail directly.
3. **Start by pulling fully back.** Then watch the nose against the horizon: pull while it rises, and push fully forward while it falls. Like a child on a swing, it goes further each time. Do not judge by the pitch rate: the slow turn hides the moment when the nose reverses.
4. When the nose drops well below the horizon and the speed builds up, release O and let go of the stick.

| Centre of gravity | Sideways push at high alpha | Stuck, of 36 steep starts | Speed brake alone | Rocking with O |
|---|---|---|---|---|
| Normal (35%) | on | 6 | 6 freed, in 6 to 10 s | 6 freed, in 7 to 8 s |
| Normal (35%) | off | 4 | 3 freed | 4 freed, in 7 to 8 s |
| Further back (37.5%) | on | 14 | 1 freed | 14 freed, in 6 to 13 s |
| Further back (37.5%) | off | 15 | 3 freed | 15 freed, in 5 to 17 s |

- **The speed brake may help, but do not rely on it.** NASA writes that it would not "be always effective". The aircraft you fly has the normal centre of gravity and the push switched on (first row).
- **Our test pilot reacts after 0.3 seconds** and always moves the right way. In the table it judged by pitch rate. Judging by the horizon and starting with a pull, as described above, freed all 12 cases we repeated, in 6 to 13 s. NASA's two recorded flights took 8 seconds with good timing and 30 with poor timing.
- **It also worked with the arrow keys and O**, in 6 to 8 s (3 tries).

What is known about this switch:
- **Published:** its principle. NASA's "pitch rocker" (pages 27 and 29) removes all automatic signals, so that the stick alone moves the tail up to 25°. The real aircraft has a manual pitch override switch that [gives the pilot control of the tail](https://flightglobal.com/f-16-spin-recovery-technique-invented/15027.article).
- **Estimated:** that it acts only above 29° alpha, and the quarter of a second. Below 29° the normal limits stay, so a careless press of O cannot overload the aircraft. We found no public figure for the real switch.

## What is NASA's and what is ours

Every number in `f16.toml` has a tag. Nearly all are `published`, and stand next to their figure number. Numbers from graphs were read by eye, to about 2%. The roll-rate limits are NASA's improved version, "control system C", because the basic one could lose control in rolls at high alpha.

| Ours | Why |
|---|---|
| Pitch reactions keep getting weaker above a dynamic pressure of 56 kPa (about 300 m/s at sea level) | NASA's graph ends there. We continue with about the highest value at which the tail does not shake |
| Rudder damping gets weaker above 48 kPa (about 280 m/s at sea level) | NASA studied slow flight and gives one value for all speeds. At Mach 1.2 at sea level the rudder then shakes when it is only 1.15 times stronger than expected |
| "1 g" is corrected for alpha | Replaces the trim wheel, which we do not have. Otherwise slow level flight turns into a climb. NASA's three trim inputs are left out |
| Spin prevention rolls towards the turn | NASA's diagram prints the opposite sign, but its text and its recorded flight show this one |
| No dead zone in the stick graphs | `controls.toml` already has one |
| Flaps never go above 0° | NASA gives no lower limit |

`f16_validation.toml` is the same without flaps, differential tail and speed brake, which the textbook aircraft lacks.

The physics takes the differential tail from the aileron angle, because NASA's wind tunnel data contain both together. It ignores our separate request, so nothing counts twice.

## Test results

Flown by computer from 80 to 300 m/s and 0 to 12 km, wherever the aircraft can fly level without afterburner (28 conditions), and at 15 faster points up to Mach 1.8.

| Test | Result |
|---|---|
| Hands off, 60 s, starting in balanced level flight | Height within 2 m, except starts above 15° alpha: +11 m, and -325 m from 22° (it lowers the nose to gain speed) |
| Full aft stick | At most 27.2° alpha and 9.2 g |
| Full aft stick with rolls and pedals | At most 29.7° and 9.6 g |
| Full forward stick | No less than -3.3 g |
| Full roll | 90° of bank in 0.9 to 1.7 s from 100 m/s up (2.3 s at worst), 0.9 to 1.2 s beyond Mach 1 |
| Sideslip in full rolls | About 4° at most from 100 m/s up, 6° when slower |
| Pull to about 3 g, 200 m/s or faster | Two thirds of the way in 0.7 to 1.3 s (1.5 s at Mach 1.8), almost no overshoot |
| Speed brake opened and closed, Mach 0.4 to 1.8 | g between 0.98 and 1.04 |
| Spins of 80° per second at 43° and 60° alpha | Slowed below 30° per second in 1 to 5 s. Then a deep stall may follow |
| Computing time | 0.01 ms per step, up to 0.09 on a busy computer (goal: 0.3) |

**Margins.** One step is 1/120 of a second.

| Controls | Result |
|---|---|
| 30% weaker or stronger, up to one step late | No shaking and nearly the same limits in level flight up to Mach 1.8 (9.5 g at worst) |
| The same in a dive to Mach 1.58 near sea level (165 kPa) | With 30% stronger controls and one step late, a tremor dies away only slowly: about 0.1 g after a small pull, up to 0.9 g after a short full pull. An artificial hard jolt at 170 kPa made it shake by 7 g, until the speed fell. With correct data and no delay, it stays calm |
| One step late | The tail shakes when it is 1.4 times stronger than expected (at 300 m/s, sea level), the rudder at 1.5 times |
| Two steps late | At 300 m/s at sea level it shakes with no error at all, and near Mach 1 when 1.1 times stronger. That is NASA's own value at 300 m/s. Our simulator has no such delay |

**Roll rate.** Full stick asks for 308° per second, but the best we measured is 218 (at 6 km and 200 m/s), and 146 to 181 beyond Mach 1 up to 6 km. This follows from NASA's design. The computer moves the ailerons in proportion to what is *missing*, so something always stays missing. It used only 11 of its 21.5° of aileron, so the ailerons are not the limit. NASA's own roll in figure 30 also reached much less than it asked for: 70 of 165. A magazine gives [about 240 for the F-16](https://theaviationist.com/2015/05/01/aileron-roll-in-t-346a/), without saying at which speed.

**Turning** at 15,000 ft (4,572 m) and 20,048 lb: at most 18.3° per second starting from Mach 0.6 and 19.7° from Mach 0.7. A simulation made by NASA's contractor gave about 19.4°. Without losing speed we get 12.1° at Mach 0.6 and 12.7° at Mach 0.7.

**Rolling against NASA's flights:** with full stick at about 25° alpha and 9 km, NASA's simulated aircraft took 2.6 s to 90° and 3.9 s to 180° (table V). Ours takes 2.4 to 2.6 s and 3.9 to 4.2 s. Starting conditions were similar, not identical.

**Against the military standard** MIL-STD-1797, as quoted in [VPI-Aero-200](https://archive.aoe.vt.edu/mason/Mason_f/VPI-Aero-200.pdf): the best grade ("level 1") asks for 90° of roll in 1.3 s at medium speed. We meet it from 130 m/s up to 3 km, and from 160 m/s above that.

## Known limits

- **More than 9 g is possible.** The worst in 240 random flights was 10.3 g, and an independent check saw 10.4 g in one of 40. It happens when you kick the rudder fully during a full pull: the aircraft snaps into a roll of about 160° per second, and rolling while swinging pushes the nose up. Without the pedals, the same flight stayed below 8.6 g. NASA's computer limits the g you ask for, not the g you get. We do not know whether later real versions are stricter.
- **Running out of speed is easy.** Hands off keeps 1 g, not level flight, so after a pull the nose keeps rising by itself. At 3 km and 200 m/s with cruise throttle, pulling fully for only 2 s and letting go took the nose to 85°. After 22 s the speed was 14 m/s, and alpha reached 100°. We tried seven pulls of 1 to 5 s: the longer ones all stood the aircraft almost on its tail. Alpha always came back to normal by itself, but the dive that follows costs several kilometres.
  **After a pull, push the nose back down while you still have speed.** Pushing fully for 4 s prevented it when started 9 s after letting go. At 13 s it was too late.
- **Full aft stick with idle throttle** can end in a tumble or a deep stall even from a shallow climb. The alpha limiter needs air speed to work.
- **Violent stick movements.** 120 random one-minute flights reached 32° and -36° alpha, -5.8 g and 30° of sideslip. NASA's system has no negative alpha limit. None got stuck.
- **Slow flight above 15° alpha** needs some aft stick, as in the real aircraft.
- **High speed.** The pitch value above 56 kPa and the rudder value above 48 kPa are ours, not NASA's.
- **No landing mode** (M6), no trim wheel, and no copy of the many later software versions of the real aircraft.
