#!/usr/bin/env python3
"""Score one search run against the ground truth of the current scene.

    python3 docs/experiments/check_people.py /tmp/run.log [scripts/people.csv]

Truth comes from `scripts/people.csv` (the people spawned at run time) plus the two
people that ship in `warehouse.sdf`, so a scrambled scene is scored automatically.
Each reported person is paired with the nearest unclaimed truth position, which
reports a miss and a duplicate as different failures instead of letting one hide
the other.
"""
import csv
import math
import re
import sys

ORIGINALS = {
    "Person 1 - Standing": (1.000, -1.000),
    "Person 2 - Walking": (-12.000, 15.000),
}

TOLERANCE = 0.5


def truth_from(csv_path):
    truth = dict(ORIGINALS)
    for row in csv.DictReader(open(csv_path)):
        if row.get("name"):
            truth[row["name"]] = (float(row["x"]), float(row["y"]))
    return truth


def reported(path):
    found = []
    pat = re.compile(r"person (\d+): map x=(-?\d+\.\d+) y=(-?\d+\.\d+), (\d+) sightings")
    for line in open(path, errors="replace"):
        m = pat.search(line)
        if m:
            found.append((int(m.group(1)), float(m.group(2)), float(m.group(3)), int(m.group(4))))
    return found


def main():
    log_path = sys.argv[1] if len(sys.argv) > 1 else "/tmp/run.log"
    csv_path = sys.argv[2] if len(sys.argv) > 2 else "scripts/people.csv"

    truth = truth_from(csv_path)
    found = reported(log_path)
    print("reported %d person(s) for %d people in the world\n" % (len(found), len(truth)))

    pairs = []
    for name, (tx, ty) in truth.items():
        for idx, x, y, sightings in found:
            pairs.append((math.hypot(x - tx, y - ty), name, idx, sightings))
    pairs.sort()

    claimed_truth, claimed_report, assigned = set(), set(), []
    print("%-18s %-24s %7s %9s" % ("truth", "reported", "error", "sightings"))
    for err, name, idx, sightings in pairs:
        if name in claimed_truth or idx in claimed_report:
            continue
        claimed_truth.add(name)
        claimed_report.add(idx)
        assigned.append((err, name))
        x, y = next((f[1], f[2]) for f in found if f[0] == idx)
        flag = "" if err <= TOLERANCE else "  <-- over %.1f m" % TOLERANCE
        print("%-18s person %-2d (%.2f, %.2f)     %7.2f%s" % (name, idx, x, y, err, flag))

    missed = [n for n in truth if n not in claimed_truth]
    extra = [f for f in found if f[0] not in claimed_report]

    print("\npeople found: %d / %d" % (len(claimed_truth), len(TRUTH_ALL := truth), ))
    if missed:
        print("missed: " + ", ".join(missed))
    if extra:
        print("extra reports (duplicates or phantoms):")
        for idx, x, y, sightings in extra:
            near = min(truth.items(), key=lambda kv: math.hypot(kv[1][0] - x, kv[1][1] - y))
            d = math.hypot(near[1][0] - x, near[1][1] - y)
            print("  person %d (%.2f, %.2f), %d sightings, %.2f m from %s" % (
                idx, x, y, sightings, d, near[0]))

    errors = [e for e, _ in assigned]
    within = sum(1 for e in errors if e <= TOLERANCE)
    print("\nwithin %.1f m: %d / %d   worst error: %.2f m" % (
        TOLERANCE, within, len(TRUTH_ALL), max(errors, default=float("nan"))))


if __name__ == "__main__":
    main()
