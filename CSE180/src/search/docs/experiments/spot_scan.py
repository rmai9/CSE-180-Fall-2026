"""List places the plan sees well (many viewpoints), for scenes that need space.

The occluded and corner cases want as few sight lines as possible; the regression
pair wants the opposite - an open stretch of floor where both people are seen from
many directions, so a fusion would show up immediately rather than being masked by
weak coverage.

Usage (inside the container, from docs/experiments):
    python3 spot_scan.py 0 12 -14 -2 5     # region x0 x1 y0 y1, minimum in-band views
"""
import math
import sys

import people_coverage as pc

X0, X1, Y0, Y1, MIN_VIEWS = (float(v) for v in sys.argv[1:6])


def main():
    wps = pc.waypoints(pc.CPP)
    print("%d viewpoints; region x %.1f..%.1f y %.1f..%.1f, at least %d views"
          % (len(wps), X0, X1, Y0, Y1, MIN_VIEWS))
    print("%-18s %6s  %s" % ("position", "views", "nearest in-band viewpoint"))

    spots = []
    x = X0
    while x <= X1:
        y = Y0
        while y <= Y1:
            r = pc.ROWS - 1 - int(round((y - pc.OY) / pc.RES))
            c = int(round((x - pc.OX) / pc.RES))
            if not (0 <= r < pc.ROWS and 0 <= c < pc.COLS) or pc.blocked[r, c]:
                y += 0.5
                continue
            views, nearest = 0, None
            for wx, wy in wps:
                d = math.hypot(wx - x, wy - y)
                if d > pc.MAX_RANGE + 1.0:
                    continue
                if pc.los(wx, wy, x, y) and pc.MIN_RANGE <= d <= pc.MAX_RANGE:
                    views += 1
                    nearest = d if nearest is None else min(nearest, d)
            if views >= MIN_VIEWS:
                spots.append((views, x, y, nearest))
            y += 0.5
        x += 0.5

    spots.sort(key=lambda s: (-s[0], s[3] or 99))
    for views, x, y, nearest in spots[:20]:
        print("(%.2f, %.2f)     %2d  %.1f m" % (x, y, views, nearest or -1))


if __name__ == "__main__":
    main()
