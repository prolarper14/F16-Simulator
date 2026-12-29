# The F-16A cockpit: how real is it?

**This is a close replica of an F-16A cockpit. It is not a verified 1:1 copy.** No public drawing with cockpit dimensions was found, so sizes were measured from photographs and depths were estimated.

You could make it more accurate with any of these:

- Your own photographs of an F-16A in a museum. The **left console** (beside the pilot's left leg, with the throttle) matters most: we found no usable picture of it. Next are the left wall, the rear of the right console, and the area behind the seat.
- Photographs taken straight at a panel, with a ruler or another object of known size in the picture.
- Measured distances: from the headrest to the instrument panel and to the HUD glass, the width between the side walls, and the size of the HUD glass.
- A public book or document with cockpit dimensions, if you own one. Please send no restricted material.

It copies an early F-16A, the version with dials. The front panel follows photographs of a real F-16A in the National Museum of the US Air Force.

Try it: `uv run python -m f22sim.render.cockpit_demo`. V changes between the outside view and the cockpit. Hold A, D, S or W to look left, right, down or back; let go to look ahead again. S shows all the instruments. A and S together show the left console, D and S the right one. This also works while paused.

## Accuracy list

### Published facts
- Seat reclined 30 degrees [1].
- View 40 degrees down over the side and 15 degrees down over the nose [1]. In the simulator the view is free to 14.4 degrees down beside the HUD and 43.8 degrees over the side. The outside model decides the height of the cockpit edge; the cockpit joins on to it, corner for corner.
- One-piece canopy without a frame in front of the pilot [1].
- Side stick on the right that first did not move at all, and later moved a little [1].

### Scaled from photographs
- Which instruments are on the front panel and pedestal, their positions, sizes and proportions [2, 3]. The scale assumes that the large dials are 3 inches wide and the RPM dial 2 inches, common instrument sizes; the two agree with each other. Expect errors of about half an inch near the middle, more at the edges.
- Dial numbers, marks and pointer angles, within a few degrees [2, 3, 4].
- Right wall: metal edge, screws, ribs, latches and the two grey handles [6, 9]. Their exact places are by eye.
- HUD control panel, stores panel, threat display, landing gear panel, stick grip, ejection handle, glareshield shape and scuffed edge [2 to 7].
- Colours, by eye.
- The landing gear panel, caution panel, small gauges and right console were seen only in photographs of later or upgraded F-16s [5, 6, 7]. An early F-16A may differ.

### Estimated
- The pilot's eye position: 4.387 m ahead of and 0.935 m above the centre of gravity, decided by the outside model (`PILOT_EYE`). It is estimated, probably good to 5 to 10 cm. The head leans on the headrest, 3 inches further back than when sitting upright; a side-view photograph [8] shows 3 to 4 inches of room there.
- The left wall: it mirrors the right wall, without the handles.
- All depths: how far away each panel is, and how much it leans.
- The size and angles of the HUD glass. Its proportions (about as high as wide) follow a photograph [3]; the camera's place is unknown, so they may be off by a tenth. Its housing now hides the nose straight ahead below about 13 degrees; the published 15 degrees is seen beside it. The real HUD's field of view was not found in a source we could check.
- The whole **left console**: no usable photograph was found. Its panel names are general knowledge about the F-16; places and shapes are guesses. Rear parts of the right console too.
- Throttle shape and travel, stick movement (2.5 degrees), and the angles at which the approach lights change (11 and 15 degrees).
- **All wording of the caution lights** on the right auxiliary panel: no photograph shows them sharply enough to read. SEC, ENGINE FAULT and INLET ICING, the PILOT FAULT display and the STORES CONFIG CAT I/III switch may belong to later versions of the F-16. We found no open source that settles it, so they are still there.
- Wording of the warning lights on the right of the glareshield; one light on the left is left blank because its label could not be read.

### Simplified
- Switches and knobs do not work.
- No pilot, harness, hoses, wiring or canopy reflections. Little detail behind the seat.
- When looking back, the pilot leans 7 inches to that side and 2 forward, to see past the headrest to the wing, tailplane and fin. How far a real pilot can lean is estimated.
- Stall, too much g, and ground proximity light only MASTER CAUTION. The real aircraft has no light for exactly these.
- The turn needle and slip ball move the right way; how far they move is estimated.
- The airspeed index marker (400) and the red striped speed limit (800) do not move. Their places come from one photograph [4].
- If a value from the simulation is not a number, the instruments keep the last good one.
- The compass shows true north, without magnetic variation. The altimeter assumes standard pressure.

## The first view

The camera looks 17.5 degrees down. That is as low as it can go on a normal wide screen while the whole HUD glass stays in view, with the horizon inside it in level flight. Airspeed, attitude, climb, angle of attack and the engine dials are visible. The altimeter sits lower, as in the real aircraft: hold S to read it. The HUD shows the altitude too.

The airspeed pointer is in two white pieces, with the Mach number between them. That is how the real one looks [2, 3, 4]. The spacing of the Mach numbers is our own choice, so that they can be read from 0.4 to 2.0; the disc shows nothing below 0.3.

Below sea level the altimeter counts back past zero: 250 feet below reads 99 750. A photograph of a parked F-16 shows such a reading, 99 600 [4].

The speed brake window reads CLOSED, or shows nine dots when open. This rests only on second-hand descriptions in internet forums, found by a web search; no photograph or official open source confirmed it.

## Which instruments work

| Works from the simulation | Worked out by us |
|---|---|
| Airspeed (calibrated knots) and Mach | RPM, turbine temperature, nozzle, oil pressure: estimated from engine power |
| Altitude, climb rate, heading, attitude (main and standby) | Fuel flow: measured from how fast the fuel falls. If the flight model burns none, estimated from power |
| Angle of attack tape and approach lights | Front and rear fuel pointers: total fuel shared equally |
| Total fuel, speed brake, stick, throttle, pedals | Cabin altitude: follows the aircraft up to 8000 ft, then holds |
| Turn needle and slip ball | |
| MASTER CAUTION and the two low fuel lights | Clock: starts at 10:00 |

Fixed: radar scope, threat display and stores panel (off), hydraulic pressure 3000 psi, oxygen, emergency power fuel, course, landing gear up. The F-16A front panel in our photographs has no g meter, so there is none; g belongs on the HUD.

## HUD, for the UI and architect roles

`ui` may only use the contracts, so it cannot reach the cockpit itself. `app` connects the two.

**What `app` passes to `ui`**, once, when the HUD is made: `HudGlass(*HUD_VISIBLE_CORNERS_M)`, from `f22sim.render.f16_cockpit.layout`. These are the corners of the part of the glass that the pilot can see, measured from the eye, in metres. The order is lower left, lower right, upper right, upper left. It reaches from about 2.3 degrees above the nose axis to 11.6 below it; the glass itself goes on to 12.5, but the sill hides that part.

**What `app` must do with the result:** `ui` returns one node with all the symbols, and `app` calls `world_view.f16.attach_hud(node)` once. `world_view.f16` is `None` for other aircraft: then there is no glass, and nothing to attach to. From then on the node is seen exactly when the cockpit is, and moves with the aircraft. `ui` still needs the snapshot every frame, but never the camera or the way the pilot looks.

**What `ui` can count on** when it draws:
- The node's origin is the pilot's eye. Axes: x right, y forward along the nose axis, z up, in metres.
- Draw a symbol in its true direction, at any distance: `(tan(right) * d, d, tan(up) * d)`. A large distance, such as 100 m, keeps it steady against the land. The cockpit's own parts then hide what is behind them. Hills and clouds nearer than that would hide it too, so turn off the depth test (`setDepthTest(False)`), draw it late (`setBin("fixed", 10)`), and cut the symbols off at the edge of the glass.
- The cockpit's lighting and pictures are turned off for it, so plain coloured lines work. Your own shader works too.
- The nose axis is not the middle of the screen: the camera looks 17.5 degrees down and turns when the pilot glances around. An attached node needs no correction for that.

## References

Read on 2026-12-24. The photographs were used only for measuring and comparing. None is in this project, and every texture is drawn by the program.

1. Wikipedia, General Dynamics F-16 Fighting Falcon, which cites Peacock 1997 and others: https://en.wikipedia.org/wiki/General_Dynamics_F-16_Fighting_Falcon
2. F-16A front panel, wide, National Museum of the US Air Force, CC BY 2.0: https://commons.wikimedia.org/wiki/File:General_Dynamics_F-16A_Fighting_Falcon_Cockpit_FrontPanel_Wide_Cold_War_NMUSAF_26Sep09_(14620247703).jpg
3. The same cockpit with the HUD, CC BY 2.0: https://commons.wikimedia.org/wiki/File:General_Dynamics_F-16A_Fighting_Falcon_Cockpit_FrontPanel_Wingman_Cold_War_NMUSAF_26Sep09_(14599548602).jpg
4. Early F-16 panel seen from the left, public domain: https://commons.wikimedia.org/wiki/File:Fighter_cockpit.jpg
5. Upgraded F-16 cockpit display, public domain: https://commons.wikimedia.org/wiki/File:F16_Cockpit,_Asian_Aerospace_2006.JPG
6. F-16D cockpit, right side, CC BY-SA 2.0: https://commons.wikimedia.org/wiki/File:F-16D_cockpit_at_EFKA.jpg
7. F-16 cockpit from the left, CC BY 3.0: https://commons.wikimedia.org/wiki/File:F16_ohjaamo.jpg
8. F-16 from the side, for the HUD and canopy edge, public domain: https://commons.wikimedia.org/wiki/File:DF-ST-92-07666_(5375899300).jpg
9. Dutch F-16A in a hangar, CC BY 2.0: https://commons.wikimedia.org/wiki/File:Last_3_F-16%27s_Twenthe_Airbase_4th_june_07_(6933071460).jpg

Not used: material from simulators, games or model makers, and aircraft manuals. The websites of the museum, the US Air Force and DTIC refuse automated reading, so their own pages were not consulted.
