# F-16A exterior: sources and accuracy

The model is an early F-16A: the version before "Block 15", with the small tail. NASA's report behind our physics [1] shows the same small tail in its sketch. It carries no weapons, and no national or unit markings.

**In short:** the wing, overall length and span match published numbers. The outline follows public drawings, usually within 2 to 8 cm. Fine details are done by eye.

## How accurate is each part?

### Published numbers, used exactly
| What | Value | Source |
|---|---|---|
| Length with nose probe | 15.09 m | [1] figure 2 |
| Length without probe | 14.52 m (47 ft 8 in) | [3] |
| Span over the wing tip launchers | 9.45 m | [1] figure 2 |
| Wing span, area, mean chord | 9.144 m, 27.87 m², 3.45 m | [1] table I |
| Wing sweep, front and back edge | 40° and 0° | [2] figure 6, wing W25 |
| Wing taper ratio | 0.227 | [2] figure 6, wing W25 |
| Centre of gravity | 35% of the mean chord | [1] table I |
| Largest speed brake angle | 60° | [1] table I (limits come from the physics) |
| Where the strakes begin, and their height | station 94.5 in, water line 91 in | [2] table 1, strake Z120, "F-16A production strake" |
| Width of the body where strake meets wing | 137.2 cm each side | [2] figure 19 |

The two lengths are both published, but NASA's sketch does not say exactly which points its 15.09 m connects. We assume: tip of the probe to the back of the fin's tip.

### Read from published drawings
| What | From | Uncertainty |
|---|---|---|
| Nose shape | [2] figure 21 | about 2 cm |
| Position of the wing along the body | graph in [2] figure 6 | about 3 cm |
| Body, canopy, intake, fin (47.5° sweep), ventral fins | between drawings [4] and [5] | 5 to 15 cm |
| Small tail: 40° sweep, 79.5 in at the root, 24 in at the tip | [1] figure 2, a small sketch | about 5 cm |
| Flaperons, rudder and leading-edge flaps | average of [1], [4], [5] | about 5 cm |

### Estimated by eye from photographs
- the exact curves between body and wing, and the shape of the wing's cross-section (its thickness, 4%, is widely quoted)
- the tail's 10° droop, and the point about which it turns
- the nozzle: 33 cm radius closed, 47 cm open, and when it opens
- inside the intake and nozzle, the flame, aerials, gun opening and launchers
- height of the centre of gravity (level with the wing)
- pilot, seat and canopy frame
- all colours, panel lines and the border between the greys (see "Colours")
- the bulges and outlines of the landing gear doors

## Measured against the drawings

We drew the model's outline over drawings [4] and [5] at the same scale. Positive means that our model is larger.

| Outline | Against [4]: average, largest | Against [5]: average, largest |
|---|---|---|
| Body and strakes, from above | 1.7 cm, +7.9 cm | 1.4 cm, +3.5 cm |
| Nose and canopy, from the side | 6.2 cm, +14.6 cm | 5.0 cm, −12.1 cm |
| Back of the body, from the side | 6.5 cm, +10.5 cm | 7.4 cm, −21.9 cm |
| Fin, from the side | 2.0 cm, +4.8 cm | 15.3 cm, −23.5 cm |
| Belly, from the side | 5.9 cm, +10.2 cm | 4.4 cm, −7.9 cm |
| Wing's front edge, position | 13 cm, 15 cm | 5 cm, 8 cm |

The drawings disagree with **each other** by 13 cm on average and 26 cm at most along the top of the aircraft, so a smaller error cannot be proven with them. Our largest deviation, 23.5 cm, is 1.6% of the length. Both drawings had to be stretched by 2 to 5% in one direction to agree with the published span and stations. Both show the later, larger tail, so the tail was compared only with NASA's sketch [1].

## Colours

**The colours mostly follow a later F-16**, from a photograph of 2008 [6]: it shows the greys most clearly. That is not strictly right for an early F-16A. One thing follows the F-16A photograph [7] instead: the fin is as dark as the wings. We measured it there: on both aircraft the fin is as dark as the wings, or darker. On the 2008 aircraft it is light. The black canopy arch also follows [7].

Our paint also receives a little light from below, as if thrown back by ground and clouds. This is tuned by eye, so that the greys stay different in the shade.

## Centre of gravity

All positions are measured in inches back from the tip of the nose cone, which NASA puts at station −5 [2, figure 21].

1. The wing's back edge is at about station 409 [2, figure 6]: 414 in from the nose.
2. Area, span and taper give a chord of 195.6 in on the centre line, so the front edge starts at 218.4 in.
3. The mean chord (135.8 in) begins 59.8 in further back, because of the 40° sweep.
4. 35% of the mean chord is another 47.5 in: **325.7 in, or 8.27 m, behind the tip of the nose cone.**

## The pilot's eye

`PILOT_EYE` in `f16_exterior.py` is (0, 4.39, 0.93): metres right, forward and up from the centre of gravity. It is **estimated**, probably good to 5 to 10 cm. Two checks: it leaves 25 cm to the glass above, and it looks 15° down over the nose and 44° down over the side. Pilots quote about 15° and 40° [9]; we found no official figure.

## Simplifications
- Landing gear comes in milestone M6. Its doors are only drawn.
- The nose of the launchers, small aerials, lights and air-data probes are simplified or missing.
- The canopy's glass has a light gold tint. Seat, headrest and pilot are simple shapes, hidden in the cockpit view.
- The body is a thin skin. A dark lining and walls close it around the pilot, so `show_outside(False)` leaves an open but closed-in tub for the cockpit to stand in. A dark deck behind the seat (from s = 186 in) stays visible.
- Flaps move as separate stiff pieces, with small steps at the hinges.

## Sources
Only openly published material was used, and nothing from it is stored in this project.

1. NASA Technical Paper 1538 (Nguyen and others, 1979): <https://ntrs.nasa.gov/citations/19800005879>
2. NASA Contractor Report 3053, forebody and nose strakes based on F-16 wind tunnel tests, volume 1 (1979): <https://ntrs.nasa.gov/citations/19790019972>
3. US Navy fact file, F-16A/B: <https://www.navy.mil/Resources/Fact-Files/Display-FactFiles/Article/2166130/f-16ab-fighting-falcon-fighter>. The page refuses automatic readers; its figures were read through a search engine's summary, so please check them once by hand.
4. US Air Force three-view drawing, public domain: <https://commons.wikimedia.org/wiki/File:General_Dynamics_F-16_Fighting_Falcon_3-view_line_drawing.svg>
5. Three-view drawing by Marek Cel, CC0 (free of copyright); F-16A Block 15. A second opinion on the first one: <https://commons.wikimedia.org/wiki/File:Lockheed_F-16A_Fighting_Falcon_3-view_line_drawing.svg>
6. US Air Force photograph of an F-16 from above, public domain: <https://commons.wikimedia.org/wiki/File:F-16_June_2008.jpg> (a later F-16, used for shape and most colours)
7. US Department of Defense photograph of two F-16As, public domain, in the US National Archives' set on Wikimedia Commons: "An air-to-air right side view of two 614th Tactical Fighter Squadron F-16A Fighting Falcon aircraft over Spain"
8. Photographs of the intake and the nozzle by Ad Meskens, only looked at: <https://commons.wikimedia.org/wiki/File:F-16_Fighting_Falcon_air_intake.JPG> and <https://commons.wikimedia.org/wiki/File:F-16_Exhaust.JPG>
9. View angles as told by an F-16 pilot: <https://migflug.com/jetflights/f-16-more-comfortable-than-airliner-pilot/> (a secondary source, read through a search summary)
10. Small tail, larger from Block 15 on, and the 30° seat: <https://en.wikipedia.org/wiki/General_Dynamics_F-16_Fighting_Falcon>
