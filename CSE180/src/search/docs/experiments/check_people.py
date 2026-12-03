#!/usr/bin/env python3
"""Score one search run against the ten-person ground truth.

    python3 docs/experiments/check_people.py /tmp/runTen2.log

Reads the node's final people list, pairs each reported person with the nearest
unclaimed truth position, and prints the error per truth position (the assignment
asks for 0.5 m), plus any truth position nobody claimed and any leftover report
(which is a duplicate of a person already matched).
"""
import math
import re
import sys

TRUTH = {
    "Person 1 - Standing": (1.000, -1.000),
    "Person 2 - Walking": (-12.000, 15.000),
    "east_aisle": (11.24, -1.33),
    "ne_corner": (11.06, 21.26),
    "sw_corner": (-12.46, -18.01),
    "nw_corner": (-12.52, 22.58),
    "centre_aisle": (-1.00, 3.29),
    "west_aisle": (-6.04, 3.80),
    "north_aisle": (-0.13, 13.61),
    "bay_east_2": (13.50, 5.25),
}

TOLERANCE = 0.5


def reported(path):
    found = []
    pat = re.compile(r"person (\d+): map x=(-?\d+\.\d+) y=(-?\d+\.\d+), (\d+) sightings")
    for line in open(path, errors="replace"):
        m = pat.search(line)
        if m:
            found.append((int(m.group(1)), float(m.group(2)), float(m.group(3)), int(m.group(4))))
    return found


def main():
    found = reported(sys.argv[1] if len(sys.argv) > 1 else "/tmp/runTen2.log")
    print("reported %d person(s) for %d people in the world\n" % (len(found), len(TRUTH)))

    pairs = []
    for name, (tx, ty) in TRUTH.items():
        for idx, x, y, sightings in found:
            pairs.append((math.hypot(x - tx, y - ty), name, idx, sightings))
    pairs.sort()

    claimed_truth, claimed_report, assigned = set(), set(), []
    print("%-22s %-28s %7s %9s" % ("truth", "reported", "error", "sightings"))
    for err, name, idx, sightings in pairs:
        if name in claimed_truth or idx in claimed_report:
            continue
        claimed_truth.add(name)
        claimed_report.add(idx)
        assigned.append(err)
        x, y, _ = next((f[1], f[2], f[3]) for f in found if f[0] == idx)
        flag = "" if err <= TOLERANCE else "  <-- over %.1f m" % TOLERANCE
        print("%-22s person %-2d (%.2f, %.2f)%12s %7.2f%s" % (
            name, idx, x, y, "", err, flag))

    missed = [n for n in TRUTH if n not in claimed_truth]
    extra = [f for f in found if f[0] not in claimed_report]

    print("\npeople found: %d / %d" % (len(claimed_truth), len(TRUTH)))
    if missed:
        print("missed: " + ", ".join(missed))
    if extra:
        print("extra reports (duplicates):")
        for idx, x, y, sightings in extra:
            near = min(TRUTH.items(), key=lambda kv: math.hypot(kv[1][0] - x, kv[1][1] - y))
            d = math.hypot(near[1][0] - x, near[1][1] - y)
            print("  person %d (%.2f, %.2f), %d sightings, %.2f m from %s" % (
                idx, x, y, sightings, d, near[0]))

    worst = max(assigned, default=float("nan"))
    within = sum(1 for err in assigned if err <= TOLERANCE)
    print("\nwithin %.1f m: %d / %d   worst error: %.2f m" % (
        TOLERANCE, within, len(TRUTH), worst))


if __name__ == "__main__":
    main()
