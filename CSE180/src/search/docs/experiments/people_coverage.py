"""For each person position, does the search plan actually see it?

Reads the WAYPOINTS table out of src/search.cpp (the source of truth), then for
each (name, x, y) in a CSV reports the nearest viewpoint with a clear line of
sight and whether the distance is inside the detector's 2.0-6.0 m band.

Usage (inside the container):
    python3 people_coverage.py ../../scripts/people.csv
"""
import csv
import math
import pathlib
import re
import sys

import numpy as np
from PIL import Image

PATH = '/opt/ros/jazzy/share/nav2_bringup/maps/warehouse.pgm'
CPP = '/MRTP/CSE180/src/search/src/search.cpp'
RES = 0.03
OX, OY = -15.1, -25.0
MIN_RANGE, MAX_RANGE = 2.0, 6.0

img = np.array(Image.open(PATH))
ROWS, COLS = img.shape
blocked = ((255.0 - img) / 255.0) > 0.10          # occupied or unknown


def los(x0, y0, x1, y1, stop_short=0.35):
    length = math.hypot(x1 - x0, y1 - y0)
    steps = max(2, int(length / 0.04))
    for i in range(steps + 1):
        t = i / steps
        if t * length > length - stop_short:
            break
        x = x0 + t * (x1 - x0)
        y = y0 + t * (y1 - y0)
        r = ROWS - 1 - int(round((y - OY) / RES))
        c = int(round((x - OX) / RES))
        if not (0 <= r < ROWS and 0 <= c < COLS) or blocked[r, c]:
            return False
    return True


def waypoints(cpp_path=CPP):
    """The plan's viewpoints, read out of the WAYPOINTS table in search.cpp."""
    text = pathlib.Path(cpp_path).read_text()
    table = text[text.index('const MapWaypoint WAYPOINTS[]'):]
    table = table[:table.index('};')]
    return [(float(a), float(b))
            for a, b in re.findall(r'\{\s*(-?\d+\.\d+),\s*(-?\d+\.\d+),', table)]


def main():
    csv_path = sys.argv[1] if len(sys.argv) > 1 else '../../scripts/people.csv'
    wps = waypoints()
    print('%d viewpoints in the plan' % len(wps))

    print('%-22s %8s %8s  %s' % ('person', 'nearest', 'LOS-m', 'assessment'))
    for row in csv.DictReader(open(csv_path)):
        if not row.get('name'):
            continue
        x, y = float(row['x']), float(row['y'])
        best_los = None
        in_band = 0
        for wx, wy in wps:
            d = math.hypot(wx - x, wy - y)
            if d > MAX_RANGE + 1.0:
                continue
            if los(wx, wy, x, y):
                best_los = d if best_los is None else min(best_los, d)
                if MIN_RANGE <= d <= MAX_RANGE:
                    in_band += 1
        if best_los is None:
            verdict = 'NO clear line of sight from any viewpoint'
        elif in_band == 0:
            verdict = 'seen, but only outside the 2-6 m band'
        else:
            verdict = 'covered by %d viewpoint(s)' % in_band
        print('%-22s %8s %8s  %s' % (row['name'], 'n/a' if best_los is None else '%.1f' % best_los,
                                     '-' if best_los is None else 'yes', verdict))


if __name__ == '__main__':
    main()
