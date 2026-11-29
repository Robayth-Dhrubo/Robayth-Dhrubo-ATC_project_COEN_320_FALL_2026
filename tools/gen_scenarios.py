#!/usr/bin/env python3
"""
Generate the load-test flight plans used in docs/REPORT.md.

The project requires the system to be tested under low, medium, high and
overload conditions, where "the system load is determined primarily by the
number of aircraft in the space, the degree of congestion in the space, and
the amount of IO traffic".  Each scenario below therefore varies all three:
the aircraft count, how tightly they are packed, and how many of them are
converging (every predicted conflict costs an alarm message to the Display).

A fixed seed keeps the data sets reproducible, so the timing numbers in the
report can be regenerated exactly.
"""
import random

XMIN, XMAX = 0, 100000
YMIN, YMAX = 0, 100000
ZMIN, ZMAX = 15000, 40000

HEADER = """# COEN 320 - Simplified En-Route ATC - {name}
# {desc}
#
# Time  ID   X       Y       Z       SpeedX  SpeedY  SpeedZ
"""


def row(t, i, x, y, z, vx, vy, vz):
    return "{:<7d} {:<4d} {:<7d} {:<7d} {:<7d} {:<7d} {:<7d} {:<7d}".format(
        int(t), int(i), int(x), int(y), int(z), int(vx), int(vy), int(vz))


def spread(n, seed, name, desc, congested=0, stagger=2):
    """n aircraft on well-separated lanes, plus `congested` converging pairs."""
    rnd = random.Random(seed)
    lines = [HEADER.format(name=name, desc=desc)]
    aid = 1
    t = 0

    # Converging pairs first: each one is a guaranteed predicted conflict and
    # therefore a guaranteed alarm, which is how IO load is dialled up.
    for k in range(congested):
        z = ZMIN + 1500 + (k % 8) * 2800
        y = 12000 + (k * 9000) % 76000
        gap = 14000 + (k % 5) * 2000
        x = 20000 + (k * 7000) % 50000
        lines.append(row(t, aid, x, y, z, 220, 0, 0)); aid += 1
        lines.append(row(t, aid, x + gap, y, z + 400, -220, 0, 0)); aid += 1
        t += stagger

    # Background traffic on separated lanes and flight levels.
    lanes = max(1, n)
    for k in range(n):
        lane = k % 12
        z = ZMIN + 1000 + lane * 2000 + (k // 12) * 300
        z = min(z, ZMAX - 800)
        if k % 4 == 0:
            x, y, vx, vy = 2000, 6000 + (k * 7700) % 88000, rnd.choice([250, 300, 400]), 0
        elif k % 4 == 1:
            x, y, vx, vy = 98000, 6000 + (k * 6100) % 88000, -rnd.choice([250, 300, 400]), 0
        elif k % 4 == 2:
            x, y, vx, vy = 4000 + (k * 5300) % 90000, 2000, 0, rnd.choice([250, 300])
        else:
            x, y, vx, vy = 4000 + (k * 4700) % 90000, 98000, 0, -rnd.choice([250, 300])
        vz = rnd.choice([0, 0, 0, 25, -25])
        lines.append(row(t, aid, x, y, z, vx, vy, vz)); aid += 1
        if k % 3 == 2:
            t += stagger
    del lanes
    return "\n".join(lines) + "\n"


def write(path, text):
    with open(path, "w") as fh:
        fh.write(text)
    print("wrote {} ({} aircraft)".format(
        path, sum(1 for l in text.splitlines()
                  if l.strip() and not l.startswith("#"))))


if __name__ == "__main__":
    write("input/planes_medium.txt", spread(
        10, 11, "MEDIUM LOAD",
        "10 aircraft on separated lanes and flight levels, 1 converging pair",
        congested=1))
    write("input/planes_high.txt", spread(
        24, 22, "HIGH LOAD",
        "28 aircraft, 2 converging pairs, denser lane spacing",
        congested=2, stagger=1))
    write("input/planes_overload.txt", spread(
        60, 33, "OVERLOAD",
        "72 aircraft and 6 converging pairs: deliberately beyond the "
        "nominal design point, used to measure graceful degradation",
        congested=6, stagger=1))
