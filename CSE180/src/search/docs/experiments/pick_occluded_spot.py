"""Find positions that are mostly hidden from the plan but still visible twice.

A person placed where only one viewpoint can see them is not a good occluded test:
the confirmation rule needs two sightings, so a single sight line means the person
can never be reported, whatever the detector does. This scans a region of the
warehouse for spots that have two or three clear in-band sight lines and stand
right next to shelving.

Usage (inside the container, from docs/experiments):
    python3 pick_occluded_spot.py 8 14 -3 10
"""
import math
import sys

import people_coverage as pc

X0, X1, Y0, Y1 = (float(v) for v in sys.argv[1:5]) if len(sys.argv) > 4 else (8, 14, -3, 10)


def near_shelf(x, y, reach=0.45):
    """True when a wall or rack is within reach, i.e. the spot is tucked in."""
    r = pc.ROWS - 1 - int(round((y - pc.OY) / pc.RES))
    c = int(round((x - pc.OX) / pc.RES))
    span = int(reach / pc.RES)
    for dr in range(-span, span + 1):
        for dc in range(-span, span + 1):
            rr, cc = r + dr, c + dc
            if 0 <= rr < pc.ROWS and 0 <= cc < pc.COLS and pc.blocked[rr, cc]:
                return True
    return False


def main():
    wps = pc.waypoints(pc.CPP)
    print("%d viewpoints; scanning x %.1f..%.1f, y %.1f..%.1f" % (len(wps), X0, X1, Y0, Y1))
    print("%-18s %6s %6s  %s" % ("position", "in-band", "los", "note"))

    best = []
    x = X0
    while x <= X1:
        y = Y0
        while y <= Y1:
            r = pc.ROWS - 1 - int(round((y - pc.OY) / pc.RES))
            c = int(round((x - pc.OX) / pc.RES))
            if not (0 <= r < pc.ROWS and 0 <= c < pc.COLS) or pc.blocked[r, c]:
                y += 0.25
                continue

            in_band = 0
            clear = 0
            nearest = None
            for wx, wy in wps:
                d = math.hypot(wx - x, wy - y)
                if d > pc.MAX_RANGE + 1.0:
                    continue
                if pc.los(wx, wy, x, y):
                    clear += 1
                    nearest = d if nearest is None else min(nearest, d)
                    if pc.MIN_RANGE <= d <= pc.MAX_RANGE:
                        in_band += 1
            if 2 <= in_band <= 3 and near_shelf(x, y):
                best.append((in_band, x, y, nearest))
            y += 0.25
        x += 0.25

    # Prefer more in-band viewpoints, then the closest nearest-viewpoint (larger
    # person in the image means a better depth sample).
    best.sort(key=lambda b: (-b[0], b[3] if b[3] else 99))
    for in_band, x, y, nearest in best[:25]:
        print("(%.2f, %.2f)      %2d  %5.1f  beside shelving" % (x, y, in_band, nearest or -1))


if __name__ == "__main__":
    main()
