"""Order the shipped WAYPOINTS table as a short tour, measured through the aisles.

Offline planning tool, not part of the robot's software. `coverage_plan.py`
chooses the viewpoints and gives them a first nearest-neighbour order using
straight-line distance; this script keeps that set and re-orders it, because in
this warehouse a straight line between two viewpoints can cross a shelf row.
The 2-opt swaps it considers are therefore scored on the length of the actual
free-space path the robot would drive, not on the cord.

Distances: 8-connected Dijkstra over map cells with >= 0.30 m clearance from
occupied space (robot radius 0.22 m + margin), edge weight = cell size, so the
result is a lower bound on what Nav2 will drive (it plans on an inflated
costmap, close enough for ordering). Two-opt from a fixed start, closed at HOME.

Usage (inside the container):
    python3 order_tour.py                 # report only, old vs new
    python3 order_tour.py --write         # rewrite the table in src/search.cpp
"""
import argparse
import math
import re

import numpy as np
from PIL import Image
from scipy import ndimage
from scipy.sparse import coo_matrix
from scipy.sparse.csgraph import dijkstra

PATH = '/opt/ros/jazzy/share/nav2_bringup/maps/warehouse.pgm'
RES = 0.03                 # m per cell
OX, OY = -15.1, -25.0      # map origin, from warehouse.yaml
HOME = (2.12, -21.30)      # robot spawn pose
ROBOT_CLEARANCE = 0.30     # 0.22 m radius + 0.08 m margin
SRC = '/MRTP/CSE180/src/search/src/search.cpp'

ROW = re.compile(r'^  \{(-?[\d.]+), (-?[\d.]+), (-?[\d.]+), "(.*)"\},$')


def read_table(text):
    body = re.search(r'const MapWaypoint WAYPOINTS\[\] = \{\n(.*?)\n\};\n', text, re.S).group(1)
    out = []
    for line in body.split('\n'):
        m = ROW.match(line)
        if not m:
            raise SystemExit('unparsed table line: %r' % line)
        out.append((float(m.group(1)), float(m.group(2)), float(m.group(3)), m.group(4)))
    return out


def grid_index(x, y, rows):
    r = rows - 1 - int(round((y - OY) / RES))
    c = int(round((x - OX) / RES))
    return r, c


def build_graph(rows, cols, walkable):
    """8-connected graph over walkable cells; node id = r * cols + c."""
    flat = np.arange(rows * cols).reshape(rows, cols)
    src, dst, w = [], [], []
    for dr, dc, dist in ((0, 1, RES), (1, 0, RES), (1, 1, RES * math.sqrt(2)),
                         (1, -1, RES * math.sqrt(2))):
        a = walkable[:rows - dr, :cols - abs(dc)] if dc >= 0 else walkable[:rows - dr, -dc:]
        b = walkable[dr:, dc:] if dc >= 0 else walkable[dr:, :cols + dc]
        both = a & b
        na = flat[:rows - dr, :cols - abs(dc)] if dc >= 0 else flat[:rows - dr, -dc:]
        nb = flat[dr:, dc:] if dc >= 0 else flat[dr:, :cols + dc]
        src.append(na[both])
        dst.append(nb[both])
        w.append(np.full(int(both.sum()), dist))
    src = np.concatenate(src)
    dst = np.concatenate(dst)
    w = np.concatenate(w)
    g = coo_matrix((np.concatenate([w, w]),
                    (np.concatenate([src, dst]), np.concatenate([dst, src]))),
                   shape=(rows * cols, rows * cols)).tocsr()
    return g


def nearest_node(x, y, rows, cols, walkable):
    r, c = grid_index(x, y, rows)
    r = min(max(r, 0), rows - 1)
    c = min(max(c, 0), cols - 1)
    if walkable[r, c]:
        return r * cols + c
    best, best_d = None, 1e9
    rad = 40                                     # up to 1.2 m away
    sub = walkable[max(0, r - rad):r + rad + 1, max(0, c - rad):c + rad + 1]
    rr, cc = np.where(sub)
    if rr.size == 0:
        raise SystemExit('no walkable cell near (%.2f, %.2f)' % (x, y))
    d = (rr + max(0, r - rad) - r) ** 2 + (cc + max(0, c - rad) - c) ** 2
    k = int(np.argmin(d))
    return (rr[k] + max(0, r - rad)) * cols + cc[k] + max(0, c - rad)


def two_opt(order, D):
    """2-opt on a closed tour whose first element is fixed at index 0."""
    n = len(order)
    improved = True
    while improved:
        improved = False
        for i in range(1, n - 1):
            for j in range(i + 1, n):
                k = (j + 1) % n
                delta = D[order[i - 1], order[j]] + D[order[i], order[k]] \
                    - D[order[i - 1], order[i]] - D[order[j], order[k]]
                if delta < -1e-6:
                    order[i:j + 1] = order[i:j + 1][::-1]
                    improved = True
    return order


def tour_len(order, D):
    return float(sum(D[order[i - 1], order[i]] for i in range(len(order))))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--write', action='store_true', help='rewrite the table in search.cpp')
    ap.add_argument('--src', default=SRC)
    args = ap.parse_args()

    text = open(args.src).read()
    table = read_table(text)

    img = np.array(Image.open(PATH))
    occ_prob = (255.0 - img) / 255.0
    occupied = occ_prob > 0.65
    free = occ_prob < 0.10
    clearance = ndimage.distance_transform_edt(~occupied) * RES
    walkable = free & (clearance >= ROBOT_CLEARANCE)
    rows, cols = img.shape
    print('map %dx%d, walkable cells: %d' % (rows, cols, int(walkable.sum())))

    nodes = {'home': nearest_node(HOME[0], HOME[1], rows, cols, walkable)}
    for i, (x, y, _, _) in enumerate(table):
        nodes[i] = nearest_node(x, y, rows, cols, walkable)

    g = build_graph(rows, cols, walkable)
    keys = ['home'] + list(range(len(table)))
    ids = np.array([nodes[k] for k in keys])
    D = np.zeros((len(keys), len(keys)))
    step = 12
    for s in range(0, len(keys), step):
        chunk = dijkstra(g, directed=False, indices=ids[s:s + step])
        D[s:s + step] = chunk[:, ids]
    if not np.isfinite(D).all():
        raise SystemExit('some viewpoint is not reachable from every other')

    # node ids in D: 0 = home, i + 1 = table[i]
    def seq(indices):
        return [0] + [i + 1 for i in indices] + [0]

    old = seq(range(len(table)))
    print('current order: %.1f m of aisle path' % tour_len(old, D))

    left = list(range(1, len(keys)))
    order = [0]
    while left:
        k = min(left, key=lambda i: D[order[-1], i])
        order.append(k)
        left.remove(k)
    order.append(0)
    print('nearest neighbour, aisle metric: %.1f m' % tour_len(order, D))
    order = two_opt(order, D)
    print('after 2-opt: %.1f m (%.1f%% shorter than now, %.0f s less at 0.5 m/s)'
          % (tour_len(order, D),
             100.0 * (tour_len(old, D) - tour_len(order, D)) / tour_len(old, D),
             (tour_len(old, D) - tour_len(order, D)) / 0.5))

    new_tbl = [table[i - 1] for i in order[1:-1]]
    if args.write:
        lines = []
        for k, (x, y, yaw, old_text) in enumerate(new_tbl):
            covers = re.search(r'covers (\d+) m2', old_text).group(1)
            lines.append('  {%.2f, %.2f, %.3f, "wp %d/%d, covers %s m2"},'
                         % (x, y, yaw, k + 1, len(new_tbl), covers))
        start = text.index('const MapWaypoint WAYPOINTS[] = {\n') \
            + len('const MapWaypoint WAYPOINTS[] = {\n')
        end = text.index('\n};\n', start)
        open(args.src, 'w').write(text[:start] + '\n'.join(lines) + text[end:])
        print('rewrote %d entries in %s' % (len(lines), args.src))
    else:
        for k, (x, y, _, _) in enumerate(new_tbl):
            print('  %2d  %6.2f %7.2f' % (k + 1, x, y))


if __name__ == '__main__':
    main()
