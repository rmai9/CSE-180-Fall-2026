"""Derive the search viewpoints from the warehouse occupancy map.

SUPERSEDED by sweep_plan.py, which plans the shipped table. The rays marched here skip
about half the floor cells at 6 m, so every coverage figure is an underestimate.

Offline planning tool, not part of the robot's software: it produces the
WAYPOINTS table that search.cpp hardcodes, as the assignment asks. The robot
spins a full turn at each viewpoint, so the camera's field of view does not
constrain the choice -- only range and line of sight do.

Coverage model
    target     a map cell a person could stand in: free floor with >= 0.15 m
               clearance, reachable-or-near-reachable, sampled on a 0.30 m grid
    viewpoint  a robot pose: walkable (>= 0.30 m clearance from occupied) and
               connected to the start pose, sampled on a lattice
    covered    the straight segment from the viewpoint to the target is free of
               occupied and unknown cells, and its length is within
               [MIN_RANGE, MAX_RANGE]

MIN_RANGE is 2.0 m because a standing person is cropped out of the frame closer
than that (measured, README step 11); MAX_RANGE is 6.0 m because that is the
conservative end of the measured detection range (6.5 m head-on, 7.5 m side-on,
>= 9.5 m for person 2).

Selection is greedy set cover, then redundant viewpoints are pruned, then the
order is a nearest-neighbour tour from the start pose.

Usage (inside the container):
    python3 coverage_plan.py                       # table for search.cpp
    python3 coverage_plan.py --png /tmp/plan.png   # plus a picture for the report
"""
import argparse
import math
import sys

import numpy as np
from PIL import Image
from scipy import ndimage

PATH = '/opt/ros/jazzy/share/nav2_bringup/maps/warehouse.pgm'
RES = 0.03                 # m per cell
OX, OY = -15.1, -25.0      # map origin, from warehouse.yaml
HOME = (2.12, -21.30)      # robot spawn pose, from tb4_warehouse.launch.py

ROBOT_CLEARANCE = 0.30     # 0.22 m radius + 0.08 m margin
PERSON_CLEARANCE = 0.15    # a person needs this much free floor to stand in
TARGET_STEP = 0.30         # coverage is measured on this grid
CANDIDATE_STEP = 0.75      # viewpoints live on this lattice


def load_map():
    img = np.array(Image.open(PATH))
    occ_prob = (255.0 - img) / 255.0
    occupied = occ_prob > 0.65
    free = occ_prob < 0.10
    unknown = ~occupied & ~free
    clearance = ndimage.distance_transform_edt(~occupied) * RES
    return img, occupied, free, unknown, clearance


def rc_of(x, y, rows):
    return rows - 1 - int(round((y - OY) / RES)), int(round((x - OX) / RES))


def xy_of(r, c, rows):
    return OX + c * RES, OY + (rows - 1 - r) * RES


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--max-range', type=float, default=6.0)
    ap.add_argument('--min-range', type=float, default=2.0)
    ap.add_argument('--rays', type=int, default=720)
    ap.add_argument('--step', type=float, default=0.06, help='ray marching step, m')
    ap.add_argument('--png', default='', help='write an annotated map picture here')
    ap.add_argument('--person-clearance', type=float, default=PERSON_CLEARANCE,
                    help='free floor a person needs to stand in, m')
    ap.add_argument('--target', type=float, default=1.0, help='stop when this fraction is covered')
    args = ap.parse_args()

    img, occupied, free, unknown, clearance = load_map()
    rows, cols = img.shape

    walkable = free & (clearance >= ROBOT_CLEARANCE)
    labels, count = ndimage.label(walkable, structure=np.ones((3, 3)))
    sr, sc = rc_of(HOME[0], HOME[1], rows)
    if not walkable[sr, sc]:
        sys.exit('start pose is not walkable on this map')
    region = labels == labels[sr, sc]
    area = region.sum() * RES * RES
    print('map %dx%d cells = %.1f x %.1f m' % (cols, rows, cols * RES, rows * RES))
    print('walkable connected to the start pose: %.1f m2' % area)

    # --- targets: floor a person could stand on, observable from somewhere ---
    near_walkable = ndimage.distance_transform_edt(~region) * RES
    standable = free & (clearance >= args.person_clearance) & (near_walkable <= args.max_range)

    step_cells = int(round(TARGET_STEP / RES))
    tg = np.zeros((rows, cols), dtype=bool)
    tg[::step_cells, ::step_cells] = True
    target_mask = standable & tg
    tr, tc = np.where(target_mask)
    n_targets = tr.size
    tex = OX + tc * RES
    tey = OY + (rows - 1 - tr) * RES
    print('target cells (%.2f m grid): %d = %.1f m2 of floor to cover'
          % (TARGET_STEP, n_targets, n_targets * TARGET_STEP * TARGET_STEP))

    slot_of = -np.ones(rows * cols, dtype=np.int32)
    slot_of[tr * cols + tc] = np.arange(n_targets, dtype=np.int32)

    # --- candidates: reachable robot poses on a lattice, with extra clearance ---
    cand_mask = np.zeros((rows, cols), dtype=bool)
    cs = int(round(CANDIDATE_STEP / RES))
    cand_mask[::cs, ::cs] = True
    cand_mask &= region & (clearance >= ROBOT_CLEARANCE + 0.05)
    cr, cc = np.where(cand_mask)
    n_cand = cr.size
    print('candidate viewpoints (%.2f m lattice): %d' % (CANDIDATE_STEP, n_cand))

    # --- coverage: march rays out of every candidate, all the way round ---
    blocked = occupied | unknown
    angles = np.arange(args.rays) * (2.0 * math.pi / args.rays)
    ts = np.arange(1, int(args.max_range / args.step) + 1) * args.step
    cos_a = np.cos(angles)[:, None]
    sin_a = np.sin(angles)[:, None]

    covered_by = [None] * n_cand
    for i in range(n_cand):
        x0, y0 = xy_of(cr[i], cc[i], rows)
        xs = x0 + ts[None, :] * cos_a
        ys = y0 + ts[None, :] * sin_a
        rr = rows - 1 - np.rint((ys - OY) / RES).astype(np.int32)
        cidx = np.rint((xs - OX) / RES).astype(np.int32)
        inside = (rr >= 0) & (rr < rows) & (cidx >= 0) & (cidx < cols)
        rr = np.clip(rr, 0, rows - 1)
        cidx = np.clip(cidx, 0, cols - 1)
        hit = blocked[rr, cidx] | ~inside
        # first blocking sample per ray, as a distance
        has_hit = hit.any(axis=1)
        first = np.where(has_hit, hit.argmax(axis=1), ts.size)
        limit = np.where(has_hit, ts[np.clip(first, 0, ts.size - 1)], args.max_range)
        valid = (ts[None, :] >= args.min_range) & (ts[None, :] <= limit[:, None])
        flat = (rr * cols + cidx)[valid]
        slots = slot_of[flat]
        keep = slots >= 0
        if keep.any():
            covered_by[i] = np.unique(slots[keep])
    print('candidates with any coverage: %d' % sum(1 for c in covered_by if c is not None))

    # --- greedy set cover ---
    covered = np.zeros(n_targets, dtype=bool)
    chosen = []
    remaining = np.array([0 if c is None else c.size for c in covered_by])
    while covered.mean() < args.target:
        # recount only where it matters: subtract what is already covered
        best, best_gain = -1, 0
        for i in range(n_cand):
            if covered_by[i] is None or remaining[i] == 0:
                continue
            gain = int(np.count_nonzero(~covered[covered_by[i]]))
            remaining[i] = gain
            if gain > best_gain:
                best, best_gain = i, gain
        if best < 0:
            break
        chosen.append(best)
        covered[covered_by[best]] = True
        print('  + viewpoint %2d (%.2f, %.2f): +%d cells -> %5.1f%% covered'
              % (len(chosen), xy_of(cr[best], cc[best], rows)[0],
                 xy_of(cr[best], cc[best], rows)[1], best_gain, 100.0 * covered.mean()))

    # --- prune viewpoints that add nothing ---
    for i in list(reversed(chosen)):
        other = np.zeros(n_targets, dtype=bool)
        for j in chosen:
            if j != i:
                other[covered_by[j]] = True
        if other.mean() >= covered.mean():
            chosen.remove(i)
            covered = other
    print('after pruning: %d viewpoints, %.1f%% of the floor covered'
          % (len(chosen), 100.0 * covered.mean()))

    # --- order: nearest neighbour from home ---
    pts = [xy_of(cr[i], cc[i], rows) for i in chosen]
    order = []
    left = list(range(len(chosen)))
    cur = HOME
    while left:
        k = min(left, key=lambda i: math.hypot(pts[i][0] - cur[0], pts[i][1] - cur[1]))
        order.append(k)
        left.remove(k)
        cur = pts[k]
    ordered = [chosen[k] for k in order]

    total = sum(math.hypot(pts[order[i]][0] - pts[order[i - 1]][0],
                           pts[order[i]][1] - pts[order[i - 1]][1])
                for i in range(1, len(order)))
    total += math.hypot(pts[order[0]][0] - HOME[0], pts[order[0]][1] - HOME[1])
    total += math.hypot(pts[order[-1]][0] - HOME[0], pts[order[-1]][1] - HOME[1])
    print('straight-line tour length: %.1f m (aisles make the driven path longer)' % total)

    # yaw: look at the centroid of the floor this viewpoint is responsible for
    print('\n// C++ table for search.cpp')
    for n, i in enumerate(ordered):
        x, y = pts[order[n]]
        slots = covered_by[i]
        ux = tex[slots].mean()
        uy = tey[slots].mean()
        yaw = math.atan2(uy - y, ux - x)
        print('  {%.2f, %.2f, %.3f, "wp %d/%d, covers %.0f m2"},'
              % (x, y, yaw, n + 1, len(ordered), slots.size * TARGET_STEP * TARGET_STEP))

    cov_mask = np.zeros((rows, cols), dtype=bool)
    cov_mask[tr[covered], tc[covered]] = True
    if covered.mean() < args.target:
        miss = target_mask & ~cov_mask
        print('\nuncovered floor: %.1f m2' % (miss.sum() * TARGET_STEP * TARGET_STEP))
        mlabel, mcount = ndimage.label(miss, structure=np.ones((3, 3)))
        sizes = ndimage.sum(np.ones_like(mlabel), mlabel, index=range(1, mcount + 1))
        for k in np.argsort(sizes)[::-1][:8]:
            ys, xs = np.where(mlabel == k + 1)
            print('  patch %5.1f m2 around (%.1f, %.1f)'
                  % (sizes[k] * TARGET_STEP * TARGET_STEP,
                     OX + xs.mean() * RES, OY + (rows - 1 - ys.mean()) * RES))

    if args.png:
        rgb = np.stack([img, img, img], axis=-1).astype(np.uint8)
        rgb[cov_mask] = [120, 200, 255]                  # blue: covered floor
        rgb[target_mask & ~cov_mask] = [255, 140, 0]     # orange: missed floor
        for n, i in enumerate(ordered):
            r, c = cr[i], cc[i]
            rgb[max(0, r - 5):r + 6, max(0, c - 5):c + 6] = [255, 0, 0]
        Image.fromarray(rgb).save(args.png)
        print('wrote %s' % args.png)


if __name__ == '__main__':
    main()
