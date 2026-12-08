"""Choose a shorter tour: fewer viewpoints, the same floor, the same people.

SUPERSEDED by sweep_plan.py, which plans the shipped table. The rays marched here skip
about half the floor cells at 6 m, so every coverage figure is an underestimate.

`coverage_plan.py` answers "which lattice poses see 98 % of the floor". Its greedy
cover keeps picking while the *whole* floor is still below the target, so the last
twenty of the 104 viewpoints bought 6-12 m2 each -- and each of them costs a drive
plus a full 6.28 rad spin. This script asks the question the plan never did: what
does a viewpoint cost, what does it buy, and where is the knee?

Cost, from the 12-person run of 2026-12-04 (`docs/results_speed_3x.md`): 3.94 s of
spin per viewpoint, and 399.7 s of driving over the whole tour, 3.84 s per metre of
aisle path. So a viewpoint is worth roughly 4 s plus the path it adds, and the
marginal gain that pays for that is about 15-20 m2 of floor. The 98 % plan keeps
going down to 6 m2.

Two constraints are enforced, because they are what the search needs rather than
what looks tidy:

  * every person in `scripts/people.csv` (plus the two that ship in the world) is
    visible from at least two viewpoints at least 1.0 m apart, within the 2-6 m
    band the projection trusts -- `stands_for_person()` in search.cpp only calls a
    candidate a person when it was corroborated from a second place, so a tour
    that leaves somebody seen from one viewpoint reports nobody there;
  * the floor coverage target asked for is never dropped below.

Model, identical to coverage_plan.py: a target cell is covered when the straight
segment from the viewpoint crosses no occupied or unknown cell and is 2.0-6.0 m
long; the robot spins a full turn, so field of view does not constrain anything.
Unlike coverage_plan.py the viewpoint lattice is a parameter, because where a
viewpoint sits matters as much as whether it exists: a 0.45 m lattice gives the
greedy four times the poses to choose from at the same coverage.

Usage (inside the container):
    python3 tour_opt.py                          # trade-off curve for the current table
    python3 tour_opt.py --step 0.45 --target 0.94 --write
"""
import argparse
import math
import re

import numpy as np
from PIL import Image
from scipy import ndimage

import order_tour as ot

PATH = '/opt/ros/jazzy/share/nav2_bringup/maps/warehouse.pgm'
RES = 0.03                 # m per cell
OX, OY = -15.1, -25.0      # map origin, from warehouse.yaml
HOME = (2.12, -21.30)      # robot spawn pose
ROBOT_CLEARANCE = 0.30     # 0.22 m radius + 0.08 m margin
PERSON_CLEARANCE = 0.40    # free floor a person needs to stand in (the shipped plan's value)
TARGET_STEP = 0.30         # coverage is measured on this grid
MIN_RANGE, MAX_RANGE = 2.0, 6.0
ROWS_RE = re.compile(r'^  \{(-?[\d.]+), (-?[\d.]+), (-?[\d.]+), "(.*)"\},$')
SRC = '/MRTP/CSE180/src/search/src/search.cpp'
PEOPLE = '/MRTP/CSE180/src/search/scripts/people.csv'
SHIPPED = [('person_1_standing', 1.00, -1.00), ('person_2_walking', -12.00, 15.00)]
SIGHTINGS_PER_VIEWPOINT = 3.94   # s of spin, measured
DRIVE_SECONDS = 399.7            # s, the whole tour's driving, measured
RUN_SECONDS = 838.0              # s, the 12-person run end to end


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


def read_table(text):
    body = re.search(r'const MapWaypoint WAYPOINTS\[\] = \{\n(.*?)\n\};\n', text, re.S).group(1)
    out = []
    for line in body.split('\n'):
        m = ROWS_RE.match(line)
        if not m:
            raise SystemExit('unparsed table line: %r' % line)
        out.append((float(m.group(1)), float(m.group(2)), float(m.group(3)), m.group(4)))
    return out


def load_people():
    people = list(SHIPPED)
    with open(PEOPLE) as handle:
        names = handle.readline().split(',')
        ix, iy = names.index('x'), names.index('y')
        for line in handle:
            if not line.strip():
                continue
            f = line.split(',')
            people.append((f[0], float(f[ix]), float(f[iy])))
    return people


def los_clear(x0, y0, x1, y1, blocked, rows, cols, step=0.05, trim=0.30):
    """True when the segment crosses no blocked cell.

    The last `trim` metres are not checked: a person stands with their own body
    inside the cell they occupy, and two of the scene's people stand on a cell the
    map calls occupied (east_mid is inside a shelf footprint), which would otherwise
    make them unseeable from everywhere.
    """
    d = math.hypot(x1 - x0, y1 - y0)
    n = max(2, int((d - trim) / step))
    t = np.linspace(0.0, (d - trim) / d, n)
    rr = (rows - 1 - np.rint((y0 + t * (y1 - y0) - OY) / RES)).astype(np.int32)
    cc = np.rint((x0 + t * (x1 - x0) - OX) / RES).astype(np.int32)
    if ((rr < 0) | (rr >= rows) | (cc < 0) | (cc >= cols)).any():
        return False
    return not blocked[rr, cc].any()


def seen_slots(x0, y0, rows, cols, slot_of, blocked, rays=720, step=0.06):
    """The target slots visible from one pose, a full turn round."""
    angles = np.arange(rays) * (2.0 * math.pi / rays)
    ts = np.arange(1, int(MAX_RANGE / step) + 1) * step
    xs = x0 + ts[None, :] * np.cos(angles)[:, None]
    ys = y0 + ts[None, :] * np.sin(angles)[:, None]
    rr = (rows - 1 - np.rint((ys - OY) / RES)).astype(np.int32)
    cidx = np.rint((xs - OX) / RES).astype(np.int32)
    inside = (rr >= 0) & (rr < rows) & (cidx >= 0) & (cidx < cols)
    rr, cidx = np.clip(rr, 0, rows - 1), np.clip(cidx, 0, cols - 1)
    hit = blocked[rr, cidx] | ~inside
    has_hit = hit.any(axis=1)
    first = np.where(has_hit, hit.argmax(axis=1), ts.size)
    limit = np.where(has_hit, ts[np.clip(first, 0, ts.size - 1)], MAX_RANGE)
    valid = (ts[None, :] >= MIN_RANGE) & (ts[None, :] <= limit[:, None])
    slots = slot_of[(rr * cols + cidx)[valid]]
    keep = slots >= 0
    return np.unique(slots[keep]) if keep.any() else np.zeros(0, dtype=np.int32)


def coverage_of_pose_list(poses, rows, cols, slot_of, blocked):
    covered = np.zeros(slot_of.max() + 1, dtype=bool)
    for x, y in poses:
        covered[seen_slots(x, y, rows, cols, slot_of, blocked)] = True
    return covered


def greedy(covered_by, n_targets):
    """Set-cover prefixes: the chosen candidates in order, with the coverage curve."""
    covered = np.zeros(n_targets, dtype=bool)
    chosen, curve = [], []
    while True:
        best, best_gain = -1, 0
        for i, cells in enumerate(covered_by):
            if cells is None:
                continue
            gain = int(np.count_nonzero(~covered[cells]))
            if gain > best_gain:
                best, best_gain = i, gain
        if best < 0:
            break
        chosen.append(best)
        covered[covered_by[best]] = True
        curve.append(float(covered.mean()))
    return chosen, curve


def person_views(people, poses, rows, cols, walls):
    """For each person, the indices of poses that see them in the 2-6 m band.

    `walls` is occupied-only: for a person the question is whether a shelf stands
    between, and the floor the map has not seen into is neither covered by the plan
    nor a wall to the camera.
    """
    out = {}
    for name, x, y in people:
        hits = [i for i, (px, py) in enumerate(poses)
                if MIN_RANGE <= math.hypot(px - x, py - y) <= MAX_RANGE
                and los_clear(px, py, x, y, walls, rows, cols)]
        out[name] = hits
    return out


def corroborated(views, pos, exclude=None):
    """At least two views at least 1.0 m apart, ignoring `exclude`."""
    pts = [pos(i) for i in views if i != exclude]
    for a in range(len(pts)):
        for b in range(a + 1, len(pts)):
            if math.hypot(pts[a][0] - pts[b][0], pts[a][1] - pts[b][1]) >= 1.0:
                return True
    return False


def add_for_people(chosen, seen, pos, covered_by, covered):
    """Add viewpoints until every person is corroborated. Returns what was added."""
    added = []
    for name, views in seen.items():
        if corroborated([i for i in views if i in chosen], pos):
            continue
        best, best_key = None, None
        for i in views:
            if i in chosen:
                continue
            fixes = sum(
                1 for other in seen.values()
                if i in other and not corroborated([j for j in other if j in chosen] + [i], pos))
            gain = 0 if covered_by[i] is None else int(np.count_nonzero(~covered[covered_by[i]]))
            key = (fixes, gain)
            if best_key is None or key > best_key:
                best, best_key = i, key
        if best is None:
            raise SystemExit('no viewpoint sees %s: the tour cannot corroborate them' % name)
        chosen.append(best)
        added.append(best)
        if covered_by[best] is not None:
            covered[covered_by[best]] = True
    return added


def coverage_of(chosen, covered_by, n_targets):
    covered = np.zeros(n_targets, dtype=bool)
    for i in chosen:
        covered[covered_by[i]] = True
    return covered


def prune(chosen, covered_by, n_targets, seen, pos, target):
    """Drop viewpoints the tour no longer needs: coverage and people still hold."""
    chosen = list(chosen)
    for i in sorted(chosen, key=lambda k: covered_by[k].size):
        trial = [j for j in chosen if j != i]
        if float(coverage_of(trial, covered_by, n_targets).mean()) < target:
            continue
        if any(not corroborated([j for j in views if j in trial], pos) for views in seen.values()):
            continue
        chosen = trial
    return chosen


def aisle_matrix(poses, rows, cols, walkable):
    """Aisle-path distance matrix over home + poses, as order_tour.py builds it."""
    nodes = [ot.nearest_node(HOME[0], HOME[1], rows, cols, walkable)]
    nodes += [ot.nearest_node(x, y, rows, cols, walkable) for x, y in poses]
    g = ot.build_graph(rows, cols, walkable)
    ids = np.array(nodes)
    D = np.zeros((len(nodes), len(nodes)))
    for s in range(0, len(nodes), 12):
        D[s:s + 12] = ot.dijkstra(g, directed=False, indices=ids[s:s + 12])[:, ids]
    if not np.isfinite(D).all():
        raise SystemExit('some viewpoint is not reachable from every other')
    return D


def order_plan(chosen, D):
    """Order the plan from home with 2-opt on the aisle path."""
    tour = [0]
    left = list(range(1, len(chosen) + 1))
    while left:
        k = min(left, key=lambda i: D[tour[-1], i])
        tour.append(k)
        left.remove(k)
    tour.append(0)
    tour = ot.two_opt(tour, D)
    return [chosen[k - 1] for k in tour[1:-1]], ot.tour_len(tour, D)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--step', type=float, default=0.45, help='viewpoint lattice, m')
    ap.add_argument('--person-clearance', type=float, default=PERSON_CLEARANCE,
                    help='free floor a person needs to stand in, m')
    ap.add_argument('--target', type=float, action='append',
                    help='coverage fraction to report (repeatable); default a curve')
    ap.add_argument('--write', action='store_true', help='rewrite the table in search.cpp')
    ap.add_argument('--src', default=SRC)
    args = ap.parse_args()

    img, occupied, free, unknown, clearance = load_map()
    rows, cols = img.shape
    blocked = occupied | unknown

    walkable = free & (clearance >= ROBOT_CLEARANCE)
    labels, _ = ndimage.label(walkable, structure=np.ones((3, 3)))
    sr, sc = rc_of(HOME[0], HOME[1], rows)
    region = labels == labels[sr, sc]

    near_walkable = ndimage.distance_transform_edt(~region) * RES
    standable = free & (clearance >= args.person_clearance) & (near_walkable <= MAX_RANGE)
    step_cells = int(round(TARGET_STEP / RES))
    tg = np.zeros((rows, cols), dtype=bool)
    tg[::step_cells, ::step_cells] = True
    target_mask = standable & tg
    tr, tc = np.where(target_mask)
    n_targets = tr.size
    tex, tey = OX + tc * RES, OY + (rows - 1 - tr) * RES
    slot_of = -np.ones(rows * cols, dtype=np.int32)
    slot_of[tr * cols + tc] = np.arange(n_targets, dtype=np.int32)
    print('floor to cover: %.1f m2 on a %.2f m grid' % (n_targets * TARGET_STEP ** 2, TARGET_STEP))

    table = read_table(open(args.src).read())
    people = load_people()

    # --- the shipped table, measured with the same model: the baseline ---------
    table_cov = coverage_of_pose_list([(x, y) for x, y, _, _ in table],
                                      rows, cols, slot_of, blocked)
    table_seen = person_views(people, [(x, y) for x, y, _, _ in table], rows, cols, occupied)
    D_table = aisle_matrix([(x, y) for x, y, _, _ in table], rows, cols, walkable)
    table_path = ot.tour_len(list(range(len(table) + 1)) + [0], D_table)
    rate = DRIVE_SECONDS / table_path
    print('shipped table: %d viewpoints, %.1f%% of the floor, %.1f m of aisle path, '
          '%.2f s per metre driven'
          % (len(table), 100.0 * table_cov.mean(), table_path, rate))
    print('  per-person views: %s'
          % ', '.join('%s %d' % (n, len(v)) for n, v in table_seen.items()))
    print('  model estimate for it: %.0f s (measured %.0f s)'
          % (SIGHTINGS_PER_VIEWPOINT * len(table) + rate * table_path, RUN_SECONDS))

    # --- candidates on the lattice --------------------------------------------
    cs = int(round(args.step / RES))
    cm = np.zeros((rows, cols), dtype=bool)
    cm[::cs, ::cs] = True
    cm &= region & (clearance >= ROBOT_CLEARANCE + 0.05)
    cr, cc = np.where(cm)
    poses = [xy_of(cr[i], cc[i], rows) for i in range(cr.size)]
    print('\ncandidates on a %.2f m lattice: %d' % (args.step, cr.size))
    covered_by = [seen_slots(x, y, rows, cols, slot_of, blocked) for x, y in poses]
    covered_by = [c if c.size else None for c in covered_by]
    print('candidates with any coverage: %d' % sum(1 for c in covered_by if c is not None))

    def pos(i):
        return poses[i]

    seen = person_views(people, poses, rows, cols, occupied)
    print('person visibility: %s' % ', '.join('%s %d' % (n, len(v)) for n, v in seen.items()))

    chosen, curve = greedy(covered_by, n_targets)
    print('greedy cover: %d viewpoints for %.1f%% of the floor' % (len(chosen), 100.0 * curve[-1]))

    targets = args.target or [0.98, 0.96, 0.94, 0.92, 0.90]
    print('\n%-7s %5s %8s %8s %6s %7s %s'
          % ('target', 'poses', 'covered', 'path m', 'est s', 'vs now', 'weakest person'))

    # Build every candidate plan first, then one distance matrix over the union of
    # them: a Dijkstra per target would repeat almost all of the work.
    plans = []
    for target in targets:
        n = next((k + 1 for k, c in enumerate(curve) if c >= target - 1e-9), len(chosen))
        plan = chosen[:n]
        covered = coverage_of(plan, covered_by, n_targets)
        plan = list(plan) + add_for_people(plan, seen, pos, covered_by, covered)
        plan = prune(plan, covered_by, n_targets, seen, pos, target)
        plans.append((target, plan))

    union = sorted({i for _, plan in plans for i in plan})
    slot = {i: k + 1 for k, i in enumerate(union)}   # 0 is home in the matrix
    D_all = aisle_matrix([poses[i] for i in union], rows, cols, walkable)

    rows_out = []
    for target, plan in plans:
        rows = [0] + [slot[i] for i in plan]
        ordered, path = order_plan(plan, D_all[np.ix_(rows, rows)])
        covered = coverage_of(ordered, covered_by, n_targets)
        seconds = SIGHTINGS_PER_VIEWPOINT * len(ordered) + rate * path
        weakest = min(((n, len([i for i in v if i in ordered])) for n, v in seen.items()),
                      key=lambda kv: kv[1])
        rows_out.append((target, ordered, covered, path, seconds))
        print('%-7.2f %5d %7.1f%% %8.1f %6.0f %6.0f s %s (%d views)'
              % (target, len(ordered), 100.0 * covered.mean(), path, seconds,
                 RUN_SECONDS - seconds, weakest[0], weakest[1]))

    best = rows_out[-1]
    target, ordered, covered, path, _ = best
    lines = []
    for k, i in enumerate(ordered):
        x, y = poses[i]
        cells = covered_by[i]
        yaw = math.atan2(tey[cells].mean() - y, tex[cells].mean() - x)
        lines.append('  {%.2f, %.2f, %.3f, "wp %d/%d, covers %d m2"},'
                     % (x, y, yaw, k + 1, len(ordered),
                        round(cells.size * TARGET_STEP * TARGET_STEP)))
    print('\n// target %.2f: %d viewpoints, %.1f%% of the floor, %.1f m of aisle path'
          % (target, len(ordered), 100.0 * covered.mean(), path))

    if args.write:
        text = open(args.src).read()
        start = text.index('const MapWaypoint WAYPOINTS[] = {\n') + \
            len('const MapWaypoint WAYPOINTS[] = {\n')
        end = text.index('\n};\n', start)
        open(args.src, 'w').write(text[:start] + '\n'.join(lines) + text[end:])
        print('rewrote %d entries in %s' % (len(lines), args.src))
    else:
        print('\n'.join(lines))


if __name__ == '__main__':
    main()
