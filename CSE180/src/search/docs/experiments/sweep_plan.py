"""Plan the tour as stops with partial sweeps, counting what is seen while driving.

`coverage_plan.py` / `tour_opt.py` assume a full 360 degree turn at every viewpoint
and nothing seen in between. Two things are wrong with that as a model of the robot:

  * the camera and the detector run while the robot drives, so most of the floor
    ahead of it has been seen before it stops;
  * search.cpp reports a person only when they were seen from two places at least
    1.0 m apart, so "seen once" is not enough to be reported.

This planner therefore scores a tour on two numbers, over the same floor model as
tour_opt.py (0.30 m grid, 2-6 m band, line of sight):

  C1  floor seen at least once;
  C2  floor seen from two camera positions >= 1.0 m apart, i.e. where a person
      would actually be reported.

and minimises time: driving + stopping + the angle swept at each stop. It starts from
the 104 viewpoints of coverage_plan.py (viewpoints_104.csv) and removes stops, shrinks
sweeps and re-orders as long as C1 and C2 stay at or above the requested floors.

Visibility is tested per floor cell. coverage_plan.py and tour_opt.py march 720 rays and
count the 0.03 m map cells they land on; at 6 m the rays are 0.05 m apart and step over
about half the sampled floor cells (309 of 561 counted from viewpoint 1), which is why
those scripts needed 104 viewpoints to reach "98 %".

Usage (inside the container):
    python3 sweep_plan.py                       # plan and report
    python3 sweep_plan.py --write               # rewrite WAYPOINTS in search.cpp
    python3 sweep_plan.py --track poses.txt     # C1 / C2 of a recorded drive
        (rows: wall_time x y yaw ..., the robot's true pose in the map frame)
"""
import argparse
import heapq
import math
import os

import numpy as np
from scipy import ndimage
from scipy.sparse import coo_matrix
from scipy.sparse.csgraph import dijkstra

import tour_opt as to

HALF_VIEW = math.radians(30.0)   # of the camera's 35.8: a person cut by the edge is not counted
SEPARATION = 1.0                 # m, VIEWPOINT_SEPARATION in search.cpp
PLAN_BAND = (2.2, 5.7)           # m: the 2-6 m band search.cpp accepts, less 0.2-0.3 m of pose error
STOP_CLEARANCE = 0.45            # m from a wall: 0.22 m footprint + 0.23 m of stopping error
DRIVE_STEP = 0.45                # m between frames while driving (1.5 m/s at 3.3 Hz)
HERE = os.path.dirname(os.path.abspath(__file__))
START_YAW = 1.57                 # rad, the launch file's spawn heading
FULL_SWEEP = math.radians(300)   # with a 60 degree view either end, all the way round
SWEEPS = [math.radians(a) for a in range(-300, 301, 30)]

# Time model, fitted to a recorded full run (docs/results_partial_sweeps.md).
T_STOP, V_DRIVE = 1.2, 1.35      # s per goal, m/s
T_SPIN, W_SPIN = 0.9, 2.0        # s per Spin action, rad/s (the URDF caps it at 2.0)
W_TURN = 2.0                     # rad/s when the controller turns the robot to its path


def wrap(a):
    return (a + math.pi) % (2 * math.pi) - math.pi


class World:
    def __init__(self, band=PLAN_BAND):
        self.band = band
        img, occ, free, unknown, clr = to.load_map()
        self.rows, self.cols = img.shape
        self.blocked = occ | unknown
        walk = free & (clr >= 0.32)
        lab, _ = ndimage.label(walk, structure=np.ones((3, 3)))
        r, c = to.rc_of(*to.HOME, self.rows)
        self.walk = lab == lab[r, c]
        self.clearance = clr
        strict = free & (clr >= to.ROBOT_CLEARANCE)
        lab, _ = ndimage.label(strict, structure=np.ones((3, 3)))
        region = lab == lab[r, c]
        near = ndimage.distance_transform_edt(~region) * to.RES
        standable = free & (clr >= to.PERSON_CLEARANCE) & (near <= to.MAX_RANGE)
        k = int(round(to.TARGET_STEP / to.RES))
        grid = np.zeros_like(standable)
        grid[::k, ::k] = True
        tr, tc = np.where(standable & grid)
        self.n = tr.size
        self.tx = to.OX + tc * to.RES
        self.ty = to.OY + (self.rows - 1 - tr) * to.RES
        self.slot = -np.ones(self.rows * self.cols, dtype=np.int64)
        self.slot[tr * self.cols + tc] = np.arange(self.n)
        # NavFn's traversal cost with this project's inflation layer (radius 1.10 m,
        # scaling 2.0, inscribed radius 0.30 m), so the modelled path keeps to the
        # middle of the aisles like the robot does.
        cost = np.where(clr < 1.10, 252 * np.exp(-2.0 * (clr - 0.30)), 0.0)
        self.weight = 1.0 + 0.8 * np.minimum(cost, 252) / 50.0
        self._graph()
        self._seen = {}

    def _graph(self):
        """8-connected graph at half the map resolution (0.06 m)."""
        walk = self.walk[::2, ::2]
        w = self.weight[::2, ::2]
        R, C = walk.shape
        ids = np.arange(R * C).reshape(R, C)
        a_, b_, d_ = [], [], []
        for dr, dc in ((0, 1), (1, 0), (1, 1), (1, -1)):
            a = (slice(0, R - dr), slice(max(0, -dc), C - max(0, dc)))
            b = (slice(dr, R), slice(max(0, dc), C + min(0, dc)))
            ok = walk[a] & walk[b]
            step = 2 * to.RES * math.hypot(dr, dc)
            a_.append(ids[a][ok])
            b_.append(ids[b][ok])
            d_.append((step * (w[a] + w[b]) / 2)[ok])
        a, b, d = map(np.concatenate, (a_, b_, d_))
        self.graph = coo_matrix((np.r_[d, d], (np.r_[a, b], np.r_[b, a])),
                                shape=(R * C, R * C)).tocsr()
        self.gr, self.gc = R, C
        rr, cc = np.where(walk)
        self.wr, self.wc = rr, cc

    def node(self, x, y):
        r, c = to.rc_of(x, y, self.rows)
        k = np.argmin((self.wr - r / 2.0) ** 2 + (self.wc - c / 2.0) ** 2)
        return int(self.wr[k] * self.gc + self.wc[k])

    def seen(self, x, y):
        """(cells in band and in sight, their bearing) from one position."""
        key = (round(x, 2), round(y, 2))
        if key not in self._seen:
            dx, dy = self.tx - key[0], self.ty - key[1]
            d = np.hypot(dx, dy)
            cells = np.where((d >= self.band[0]) & (d <= self.band[1]))[0]
            # One sample per 0.05 m of the longest sight line, for every cell at once.
            t = np.linspace(0.0, 1.0, int(to.MAX_RANGE / 0.05))[None, :]
            xs = key[0] + dx[cells, None] * t
            ys = key[1] + dy[cells, None] * t
            rr = np.clip(self.rows - 1 - np.rint((ys - to.OY) / to.RES).astype(int),
                         0, self.rows - 1)
            cc = np.clip(np.rint((xs - to.OX) / to.RES).astype(int), 0, self.cols - 1)
            cells = cells[~self.blocked[rr, cc].any(axis=1)]
            self._seen[key] = (cells, np.arctan2(dy[cells], dx[cells]))
        return self._seen[key]

    def seen_heading(self, x, y, yaw, extra=0.0):
        """Cells seen while the heading goes from yaw to yaw + extra (signed)."""
        cells, bearing = self.seen(x, y)
        if abs(extra) + 2 * HALF_VIEW >= 2 * math.pi:
            return cells
        mid = yaw + extra / 2
        off = np.abs((bearing - mid + math.pi) % (2 * math.pi) - math.pi)
        return cells[off <= abs(extra) / 2 + HALF_VIEW]


class Paths:
    """Driven path, length and frames between any two stops (index 0 is home)."""

    def __init__(self, world, stops):
        self.w, self.stops = world, stops
        self.nodes = [world.node(x, y) for x, y in stops]
        self.dist, self.pred = dijkstra(world.graph, directed=False, indices=self.nodes,
                                        return_predecessors=True)
        self.cache = {}

    def leg(self, i, j):
        if (i, j) not in self.cache:
            k, out = self.nodes[j], []
            while k != self.nodes[i]:
                out.append(k)
                k = self.pred[i, k]
            out.append(k)
            out = np.array(out[::-1])
            x = to.OX + 2 * (out % self.w.gc) * to.RES
            y = to.OY + (self.w.rows - 1 - 2 * (out // self.w.gc)) * to.RES
            if out.size > 9:     # the grid path zig-zags; the controller does not
                x = ndimage.uniform_filter1d(x, 9, mode='nearest')
                y = ndimage.uniform_filter1d(y, 9, mode='nearest')
            s = np.r_[0, np.cumsum(np.hypot(np.diff(x), np.diff(y)))]
            length = float(s[-1])
            frames = []
            if length > 0.3:
                at = np.arange(0.0, length, DRIVE_STEP)
                px, py = np.interp(at, s, x), np.interp(at, s, y)
                qx, qy = np.interp(at + 0.6, s, x), np.interp(at + 0.6, s, y)
                bx, by = np.interp(at - 0.3, s, x), np.interp(at - 0.3, s, y)
                yaw = np.arctan2(qy - by, qx - bx)
                frames = list(zip(px, py, yaw))
            self.cache[(i, j)] = (length, frames)
        return self.cache[(i, j)]


class Score:
    """C1 / C2 of a list of (position, cells) views."""

    def __init__(self, n):
        self.n = n

    def __call__(self, views):
        cells = np.concatenate([c for _, _, c in views])
        x = np.concatenate([np.full(c.size, x) for x, _, c in views])
        y = np.concatenate([np.full(c.size, y) for _, y, c in views])
        seen = np.zeros(self.n, dtype=bool)
        seen[cells] = True
        two = np.zeros(self.n, dtype=bool)
        # Two views >= 1 m apart along any of 8 directions are >= 1 m apart.
        for a in np.arange(8) * math.pi / 8:
            p = x * math.cos(a) + y * math.sin(a)
            lo = np.full(self.n, np.inf)
            hi = np.full(self.n, -np.inf)
            np.minimum.at(lo, cells, p)
            np.maximum.at(hi, cells, p)
            two |= (hi - lo) >= SEPARATION
        return seen, two


class Tour:
    """order: stop indices; sweep[i]: signed angle turned at stop i, from arrival."""

    def __init__(self, world, paths, start_yaw):
        self.w, self.p, self.start_yaw = world, paths, start_yaw
        self.score = Score(world.n)
        self.leg_views = {}

    def views_of_leg(self, i, j):
        if (i, j) not in self.leg_views:
            self.leg_views[(i, j)] = [
                (x, y, self.w.seen_heading(x, y, yaw)) for x, y, yaw in self.p.leg(i, j)[1]]
        return self.leg_views[(i, j)]

    def headings(self, i, j):
        f = self.p.leg(i, j)[1]
        return (f[0][2], f[-1][2]) if f else (None, None)

    def evaluate(self, order, sweep):
        t, views = 0.0, []
        yaw, prev = self.start_yaw, 0
        plan = []
        for i in order + [0]:
            length, frames = self.p.leg(prev, i)
            if frames:
                turn = abs(wrap(frames[0][2] - yaw))
                t += max(0.0, turn - 0.6) / W_TURN
                yaw = frames[-1][2]
            t += T_STOP + length / V_DRIVE
            views += self.views_of_leg(prev, i)
            if i:
                x, y = self.p.stops[i]
                s = sweep[i]
                views.append((x, y, self.w.seen_heading(x, y, yaw, s)))
                plan.append((i, yaw, s))
                if s:
                    t += T_SPIN + abs(s) / W_SPIN
                    yaw = wrap(yaw + s)
            prev = i
        return t, views, plan

    def c(self, views):
        seen, two = self.score(views)
        return float(seen.mean()), float(two.mean())


def reorder(order, paths):
    """2-opt and or-opt (move a run of up to 3 stops) on driven length, closed at home."""
    D = np.array([[paths.dist[i, paths.nodes[j]] for j in range(len(paths.stops))]
                  for i in range(len(paths.stops))])
    tour = [0] + list(order) + [0]

    def two_opt():
        better = False
        for i in range(1, len(tour) - 2):
            for j in range(i + 1, len(tour) - 1):
                d = D[tour[i - 1], tour[j]] + D[tour[i], tour[j + 1]] \
                    - D[tour[i - 1], tour[i]] - D[tour[j], tour[j + 1]]
                if d < -1e-6:
                    tour[i:j + 1] = tour[i:j + 1][::-1]
                    better = True
        return better

    def or_opt():
        for n in (1, 2, 3):
            for i in range(1, len(tour) - n):
                seg = tour[i:i + n]
                rest = tour[:i] + tour[i + n:]
                gain = D[tour[i - 1], seg[0]] + D[seg[-1], tour[i + n]] \
                    - D[tour[i - 1], tour[i + n]]
                for k in range(1, len(rest)):
                    for s in (seg, seg[::-1]):
                        add = D[rest[k - 1], s[0]] + D[s[-1], rest[k]] - D[rest[k - 1], rest[k]]
                        if add < gain - 1e-6:
                            tour[:] = rest[:k] + s + rest[k:]
                            return True
        return False

    while two_opt() or or_opt():
        pass
    return tour[1:-1]


def optimise(tour, order, sweep, c1_min, c2_min, log=print):
    """Lazy greedy: apply the change that saves most time per floor lost, while both hold.

    A change only gets more expensive as others are applied (less overlap is left), so
    a stale key is an upper bound and only the top of the heap needs re-evaluating.
    """
    t, views, _ = tour.evaluate(order, sweep)
    c1, c2 = tour.c(views)

    def price(i, s):
        if s is None:
            o2, s2 = [k for k in order if k != i], sweep
        else:
            o2, s2 = order, {**sweep, i: s}
        t2, v2, _ = tour.evaluate(o2, s2)
        if t - t2 <= 0.05:
            return None
        a, b = tour.c(v2)
        if a < c1_min or b < c2_min:
            return None
        loss = max(0.0, c1 - a) * 3.0 + max(0.0, c2 - b)
        return (t - t2) / (loss + 2e-4), o2, s2, t2, a, b

    while True:                      # until a full pass finds nothing left to apply
        heap = [(-1e18, i, n, s) for i in order for n, s in enumerate([None] + SWEEPS)
                if s is None or abs(s) < abs(sweep[i]) - 1e-6]
        heapq.heapify(heap)
        applied = 0
        while heap:
            _, i, n, s = heapq.heappop(heap)
            if i not in order or (s is not None and abs(s) >= abs(sweep[i]) - 1e-6):
                continue
            got = price(i, s)
            if got is None:
                continue
            if heap and -got[0] > heap[0][0] + 1e-9:
                heapq.heappush(heap, (-got[0], i, n, s))
                continue
            _, order, sweep, t, c1, c2 = got
            applied += 1
        log('  pass: %d changes, %d stops, %.0f s, C1 %.4f, C2 %.4f'
            % (applied, len(order), t, c1, c2))
        if not applied:
            return order, sweep


def local_moves(tour, order, sweep, c1_min, c2_min):
    """Reverse a run of stops, or move one stop elsewhere, when that is faster and covers."""
    t = tour.evaluate(order, sweep)[0]
    improved = True
    while improved:
        improved = False
        n = len(order)
        tries = [order[:i] + order[i:j][::-1] + order[j:]
                 for i in range(n) for j in range(i + 2, n + 1)]
        for i in range(n):
            rest = order[:i] + order[i + 1:]
            tries += [rest[:k] + [order[i]] + rest[k:] for k in range(n) if k != i]
        timed = []
        for o2 in tries:
            t2, v2, _ = tour.evaluate(o2, sweep)
            if t2 < t - 0.3:
                timed.append((t2, o2, v2))
        for t2, o2, v2 in sorted(timed, key=lambda k: k[0]):
            a, b = tour.c(v2)
            if a >= c1_min and b >= c2_min:
                order, t, improved = o2, t2, True
                break
    return order


def relocate(tour, order, sweep, pool, c1_min, c2_min):
    """Replace a stop by an unused position within 3 m when that is faster and covers."""
    t = tour.evaluate(order, sweep)[0]
    stops = tour.p.stops
    for i in list(order):
        best = None
        for j in pool:
            if j in order or math.dist(stops[i], stops[j]) > 3.0:
                continue
            for s in SWEEPS:
                if abs(s) > abs(sweep[i]) + 1e-6:
                    continue
                o2 = [j if k == i else k for k in order]
                s2 = {**sweep, j: s}
                t2, v2, _ = tour.evaluate(o2, s2)
                if t2 < (best[0] if best else t - 0.2):
                    a, b = tour.c(v2)
                    if a >= c1_min and b >= c2_min:
                        best = (t2, o2, s2)
        if best:
            t, order, sweep = best
    return order, sweep


def plan(tour, order, sweep, pool, c1_min, c2_min, log=print):
    best = tour.evaluate(order, sweep)[0]
    while True:
        order, sweep = optimise(tour, order, sweep, c1_min, c2_min, log)
        order = local_moves(tour, order, sweep, c1_min, c2_min)
        order, sweep = relocate(tour, order, sweep, pool, c1_min, c2_min)
        t = tour.evaluate(order, sweep)[0]
        log('  round: %d stops, %.0f s' % (len(order), t))
        if t > best - 1.0:
            return order, sweep
        best = t


def track_coverage(world, path, rate=3.0):
    """C1 / C2 of a recorded drive, sampling the true pose at the detector's rate."""
    d = np.loadtxt(path)
    views, last = [], -1e9
    for row in d:
        if row[0] - last >= 1.0 / rate - 0.02:
            last = row[0]
            views.append((row[1], row[2], world.seen_heading(row[1], row[2], row[3])))
    return views


def draw(world, order, rows, paths, out):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    _, occ, _, unknown, _ = to.load_map()
    ext = [to.OX, to.OX + world.cols * to.RES, to.OY, to.OY + world.rows * to.RES]
    fig, ax = plt.subplots(figsize=(7, 11))
    ax.imshow(np.where(occ, 0.0, np.where(unknown, 0.6, 1.0)), cmap='gray', extent=ext)
    for i, j in zip([0] + order, order + [0]):
        f = paths.leg(i, j)[1]
        pts = [paths.stops[i]] + [(x, y) for x, y, _ in f] + [paths.stops[j]]
        ax.plot(*zip(*pts), '-', color='tab:blue', lw=1.2)
    for k, (x, y, yaw, sweep) in enumerate(rows):
        if sweep:
            lo, hi = sorted((yaw, yaw + sweep))
            a = np.linspace(lo - HALF_VIEW, hi + HALF_VIEW, 60) if hi - lo < 5.2 \
                else np.linspace(0, 2 * math.pi, 60)
            ax.fill(np.r_[x, x + 0.9 * np.cos(a)], np.r_[y, y + 0.9 * np.sin(a)],
                    color='tab:orange', alpha=0.45, lw=0)
        ax.plot(x, y, '.', color='tab:red', ms=5)
        ax.annotate(str(k + 1), (x, y), fontsize=7, xytext=(2, 2), textcoords='offset points')
    ax.plot(*to.HOME, '*', color='tab:green', ms=12)
    ax.set_xlabel('map x [m]')
    ax.set_ylabel('map y [m]')
    ax.set_title('%d stops; orange: directions swept at the stop' % len(rows))
    fig.savefig(out, dpi=110, bbox_inches='tight')


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--c1', type=float, default=0.998, help='floor seen at least once')
    ap.add_argument('--c2', type=float, default=0.99, help='floor seen from two places')
    ap.add_argument('--src', default=to.SRC)
    ap.add_argument('--track', help='score a recorded drive instead of planning')
    ap.add_argument('--rate', type=float, default=3.0, help='detector rate for --track, Hz')
    ap.add_argument('--write', action='store_true')
    args = ap.parse_args()

    if args.track:
        world = World((to.MIN_RANGE, to.MAX_RANGE))
        seen, two = Score(world.n)(track_coverage(world, args.track, args.rate))
        print('%s at %.1f Hz: C1 %.2f %%, C2 %.2f %% of %.1f m2' % (
            args.track, args.rate, 100 * seen.mean(), 100 * two.mean(),
            world.n * to.TARGET_STEP ** 2))
        return

    world = World()
    pool = np.loadtxt(os.path.join(HERE, 'viewpoints_104.csv'), delimiter=',', skiprows=1)
    stops = [to.HOME] + [tuple(p) for p in pool]
    paths = Paths(world, stops)
    tour = Tour(world, paths, START_YAW)
    every = list(range(1, len(stops)))
    roomy = [i for i in every
             if world.clearance[to.rc_of(*stops[i], world.rows)] >= STOP_CLEARANCE]
    print('%d of %d viewpoints have %.2f m of clearance' % (
        len(roomy), len(every), STOP_CLEARANCE))

    def report(name, order, sweep):
        t, views, steps = tour.evaluate(order, sweep)
        c1, c2 = tour.c(views)
        wide = Tour(World((to.MIN_RANGE, to.MAX_RANGE)), paths, START_YAW)
        w1, w2 = wide.c(wide.evaluate(order, sweep)[1])
        print('%s: %d stops, %.0f m, %.1f turns, %.0f s; C1 %.2f %% C2 %.2f %% '
              '(whole 2-6 m band: %.2f %% / %.2f %%)' % (
                  name, len(order),
                  sum(paths.leg(i, j)[0] for i, j in zip([0] + order, order + [0])),
                  sum(abs(sweep[i]) for i in order) / (2 * math.pi), t,
                  100 * c1, 100 * c2, 100 * w1, 100 * w2))
        return steps

    report('104 full turns', every, {i: 2 * math.pi for i in every})
    order = reorder(roomy, paths)
    order, sweep = plan(tour, order, {i: FULL_SWEEP for i in order}, roomy, args.c1, args.c2)
    rows = [(*stops[i], yaw, s) for i, yaw, s in report('this plan', order, sweep)]

    lines = ['  {%.2f, %.2f, %.3f, %.3f},' % r for r in rows]
    if args.write:
        text = open(args.src).read()
        head = 'const MapWaypoint WAYPOINTS[] = {\n'
        start = text.index(head) + len(head)
        end = text.index('\n};\n', start)
        open(args.src, 'w').write(text[:start] + '\n'.join(lines) + text[end:])
        draw(world, order, rows, paths, os.path.join(HERE, 'sweep_plan.png'))
        print('rewrote %d entries in %s' % (len(lines), args.src))
    else:
        print('\n'.join(lines))


if __name__ == '__main__':
    main()
