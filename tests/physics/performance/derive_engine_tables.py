"""Shows, and repeats, how the thrust tables in config/aircraft/f16 were made. Not a test.

Run: uv run python tests/physics/performance/derive_engine_tables.py        (check the files)
     uv run python tests/physics/performance/derive_engine_tables.py write  (rewrite them)

NASA TP-1538 gives thrust only up to Mach 1 and 50 000 ft. This script adds the rest:

1. Afterburner, Mach 1.2 to 2: read by eye from the chart of installed F-16 thrust in ICAS
   2008-286, figure 4 ("Maximum Power" lines). The chart and NASA's table agree up to Mach 1.
   The chart is a scan the paper reprints without saying where it is from. The paper's own
   engine model covers only speeds below Mach 1, so it does not confirm this part. A second
   set of lines, "Vmax Power", is higher (about 5% at Mach 2, 40 000 ft) and is not used.
2. Dry, Mach 1.2 to 2: no public F-16 figure was found. A jet's net thrust is what leaves the
   nozzle (gross thrust) minus the push needed to swallow the air (ram drag = airflow x
   speed). NASA TP-1228 measured, for an F100 engine, how much the afterburner multiplies the
   gross thrust, and how much air the engine swallows. That is enough to work back from the
   afterburner thrust to the dry thrust. The result is scaled to meet NASA's table at Mach 1.
3. Idle above Mach 1: held at the Mach 1 value.
4. Above 50 000 ft: dry and afterburner thrust keep falling by the same factor per 10 000 ft
   as between 40 000 and 50 000 ft. Idle thrust falls with the air pressure, and is kept
   from exceeding dry thrust. Above 80 000 ft engine.py scales everything with the pressure.

Method 2 gives dry thrust that rises with altitude near sea level from Mach 1.4 (10 389 lbf at
sea level, 10 869 at 10 000 ft). There the afterburner line has ended and its last value is held
while the ram drag keeps growing. The real F-16 does not fly that fast that low.

NASA's own table gives more thrust at idle than at full dry power at 50 000 ft below about
Mach 0.4. That cannot be right, but the F-16 cannot fly there, so the numbers are left alone.
"""

import sys
from math import sqrt
from pathlib import Path

from f22sim.physics.atmosphere import standard_air
from f22sim.physics.propulsion_data import entering_air
from f22sim.physics.tables import load_csv

FOLDER = Path(__file__).parents[3] / "config" / "aircraft" / "f16" / "propulsion"
MACHS = (0, 0.2, 0.4, 0.6, 0.8, 1, 1.2, 1.4, 1.6, 1.8, 2)
NASA_ALTITUDES_FT = (0, 10000, 20000, 30000, 40000, 50000)
HIGH_ALTITUDES_FT = (55000, 60000, 65000, 70000, 80000)

# NASA TP-1538 table VI(b), pounds-force. The Mach 0 column is from Stevens & Lewis.
NASA = {
    "idle": (
        (1060, 635, 60, -1020, -2700, -3600),
        (670, 425, 25, -710, -1900, -1400),
        (880, 690, 345, -300, -1300, -595),
        (1140, 1010, 755, 350, -247, -342),
        (1500, 1330, 1130, 910, 600, -200),
        (1860, 1700, 1525, 1360, 1100, 700),
    ),
    "dry": (
        (12680, 12680, 12610, 12640, 12390, 11680),
        (9150, 9150, 9312, 9839, 10176, 9848),
        (6200, 6313, 6610, 7090, 7750, 8050),
        (3950, 4040, 4290, 4660, 5320, 6100),
        (2450, 2470, 2600, 2840, 3250, 3800),
        (1400, 1400, 1560, 1660, 1930, 2310),
    ),
    "afterburner": (
        (20000, 21420, 22700, 24240, 26070, 28886),
        (15000, 15700, 16860, 18910, 21075, 23319),
        (10800, 11225, 12250, 13760, 15975, 18300),
        (7000, 7323, 8154, 9285, 11115, 13484),
        (4000, 4435, 5000, 5700, 6860, 8642),
        (2500, 2600, 2835, 3215, 3950, 5057),
    ),
}

# ICAS 2008-286 figure 4, Mach 1.2, 1.4, 1.6, 1.8 and 2, read to about 200 lbf. Each line
# of the chart ends somewhere, at about Mach 1.2, 1.5, 1.6, 1.8, 2 and 2 from sea level up. Shorter
# rows here stop with them. The third value for 10 000 ft is the end of its line, at Mach 1.5.
CHART = (
    (32100,),
    (25850, 29100, 29900),
    (20450, 22850, 24300),
    (15500, 17450, 18700, 19450),
    (10450, 11900, 12850, 13500, 13900),
    (6050, 6850, 7350, 7750, 8100),
)

# NASA TP-1228 figure 7: gross thrust with full afterburner / without, by Mach number.
AFTERBURNER_GAIN = ((0.9, 1.62), (1.4, 1.60), (1.6, 1.64), (2.0, 1.55))
# Corrected airflow against the temperature of the entering air; airflow.csv says how it was made.
_AIRFLOW_CSV = load_csv(FOLDER / "airflow.csv")
AIRFLOW = [
    (theta, percent)
    for theta, (percent,) in zip(_AIRFLOW_CSV.row_points, _AIRFLOW_CSV.rows, strict=True)
]
STATIC_AIRFLOW_LB_PER_S = 228.0  # ICAS 2008-286 table 1
FOOT_M, G_FTPS2 = 0.3048, 32.174


def line(points, x):
    """Straight lines between points; the first and last values are held outside them."""
    for (x0, y0), (x1, y1) in zip(points, points[1:], strict=False):
        if x <= x1:
            return y0 + (y1 - y0) * max(0.0, x - x0) / (x1 - x0)
    return points[-1][1]


def ram_drag_lbf(altitude_ft, mach):
    delta, theta = entering_air(altitude_ft * FOOT_M, mach)
    airflow = STATIC_AIRFLOW_LB_PER_S * line(AIRFLOW, theta) / line(AIRFLOW, 1.0)
    speed_mps = mach * standard_air(altitude_ft * FOOT_M).speed_of_sound_mps
    return airflow * delta / sqrt(theta) * speed_mps / FOOT_M / G_FTPS2


def dry_from_afterburner(altitude_ft, mach, afterburner_lbf):
    ram = ram_drag_lbf(altitude_ft, mach)
    return (afterburner_lbf + ram) / line(AFTERBURNER_GAIN, mach) - ram


def tables():
    result = {"idle": [], "dry": [], "afterburner": []}
    for i, altitude_ft in enumerate(NASA_ALTITUDES_FT):
        charted = CHART[i] + (CHART[i][-1],) * (5 - len(CHART[i]))
        dry, burning = NASA["dry"][i], NASA["afterburner"][i]
        meet = dry[-1] / dry_from_afterburner(altitude_ft, 1.0, burning[-1])
        result["afterburner"].append((*burning, *charted))
        result["dry"].append(
            dry
            + tuple(
                round(meet * dry_from_afterburner(altitude_ft, mach, thrust))
                for mach, thrust in zip(MACHS[6:], charted, strict=True)
            )
        )
        result["idle"].append(NASA["idle"][i] + (NASA["idle"][i][-1],) * 5)
    at_50000 = standard_air(50000 * FOOT_M).pressure_pa
    for altitude_ft in HIGH_ALTITUDES_FT:
        steps = (altitude_ft - 50000) / 10000
        for name in ("dry", "afterburner"):
            at_40, at_50 = result[name][4:6]
            result[name].append(
                tuple(round(b * (b / a) ** steps) for a, b in zip(at_40, at_50, strict=True))
            )
        thinner = standard_air(altitude_ft * FOOT_M).pressure_pa / at_50000
        result["idle"].append(
            tuple(
                min(round(idle * thinner), dry)
                for idle, dry in zip(result["idle"][5], result["dry"][-1], strict=True)
            )
        )
    return result


NOTES = {
    "idle": "Above Mach 1 the Mach 1 value is held.",
    "dry": "Mach 1.2 to 2 is worked out from the afterburner table and NASA TP-1228.",
    "afterburner": "Mach 1.2 to 2 is read from ICAS 2008-286 figure 4 (about +-200 lbf); beyond "
    "the chart's\n# lines (sea level above 1.2, 10 000 ft above 1.5, 20 000 ft above 1.6, "
    "30 000 ft above 1.8)\n# the last value is held.",
}


def text(name, rows):
    heading = (
        f"# Net thrust in pounds-force ({name}): one column per Mach number\n"
        "# tag: estimated\n"
        "# source: Mach 0.2 to 1 up to 50 000 ft is published: NASA TP-1538 table VI. Mach 0 up\n"
        "# to 50 000 ft is published: SL in aircraft.toml. The rest is estimated.\n"
        f"# {NOTES[name]}\n"
        "# Made by tests/physics/performance/derive_engine_tables.py, which explains the method.\n"
    )
    altitudes = NASA_ALTITUDES_FT + HIGH_ALTITUDES_FT
    lines = [",".join(["altitude_ft", *(f"{mach:g}" for mach in MACHS)])]
    lines += [
        ",".join(map(str, (altitude, *row))) for altitude, row in zip(altitudes, rows, strict=True)
    ]
    return heading + "\n".join(lines) + "\n"


def main():
    for name, rows in tables().items():
        path = FOLDER / f"thrust_{name}_lbf.csv"
        if sys.argv[1:] == ["write"]:
            path.write_text(text(name, rows), encoding="utf-8", newline="\n")
        same = path.read_text(encoding="utf-8") == text(name, rows)
        print(f"{path.name}: {'matches' if same else 'DIFFERS from'} the method described here")


if __name__ == "__main__":
    main()
