# The scrambled scene, and the two-people-1.5-m-apart regression

`docs/results_ten_people.md` validated the search against ten people, but an audit of
that work found the merge rule could silently fuse two people standing close
together, and every previous scene had all its people well separated, so nothing
tested it. This is the scene that does, plus a scrambled re-run of everything else.

## What changed in the merge rule, and why

Two rules now, and the distinction is the point:

1. **Association** (`add_sighting`). A sighting joins the nearest candidate whose
   gate it falls inside. The gate grows with support: `0.6 + 0.075·min(sightings, 8)`
   m, so 0.6 m for a fresh candidate and 1.2 m once a candidate has eight sightings.
   A candidate that has been seen many times has a stable mean, while its individual
   placements still scatter by up to ~1 m from viewpoint to viewpoint, so a fixed
   0.6 m gate seeded a second "person" for someone already found.
2. **Merging** (`merge_candidates`). Two candidates join only when their means are
   within `MERGE_RADIUS` (0.6 m) **and** at most one of them already has
   `ESTABLISHED_SIGHTINGS` (3) sightings. Merging exists to absorb a seed into a person
   already found; once both candidates stand for a person, they are never joined,
   however close their means drift.

The previous version also merged candidates whose individual *sightings* came within
0.6 m. That absorbed strays but it chained: with the ~0.35 m scatter the earlier runs
show, two different people 1.5 m apart had sightings that touched, so they collapsed
into one candidate in most arrangements. Strays are now prevented at association time
instead, and the merge that remains is bounded structurally: a pair 1.5 m apart can
neither be chained by their sightings nor absorbed once both have been seen three times.

## The scene

Twelve people: the two that ship in `warehouse.sdf`, plus ten spawned at run time from
`scripts/people.csv`. Every added person moved to a new area; the two hard cases are
retained but in different parts of the warehouse, and the regression pair is new.

| Person | Position | Views | Role |
|---|---|---|---|
| Person 1 - Standing | (1.00, −1.00) | — | from `warehouse.sdf` |
| Person 2 - Walking | (−12.00, 15.00) | — | from `warehouse.sdf` |
| occluded_west | (−9.75, 4.50) | 3 | **partly behind shelving**, now beside the *west* racks instead of the east ones |
| corner_sw | (−8.00, −24.50) | 3 | **rarely covered floor**, now the south-west corner instead of the north-east |
| **pair_a** | (5.75, −2.00) | 7 | **regression: 1.50 m from pair_b** |
| **pair_b** | (7.25, −2.00) | 8 | **regression: 1.50 m from pair_a** |
| se_bay | (12.00, −18.00) | 6 | general |
| east_mid | (12.50, 8.00) | 4 | general |
| north_win | (2.00, 20.00) | 4 | general |
| nw_aisle | (−13.00, 18.00) | 4 | general |
| south_bay | (7.00, −22.00) | 7 | general |
| north_aisle | (−6.00, 8.00) | 6 | general |

The pair stands in open floor seen from 7 and 8 viewpoints — the opposite of the
occluded case on purpose: a fusion must show up as one report where there should be
two, not be excused by weak coverage. Both were confirmed against Gazebo at exactly
`[5.750000 -2.000000]` and `[7.250000 -2.000000]`, i.e. 1.50 m apart.

## Result

Three runs of the scene. Run B is the one whose per-person table is below, because it
is also the run with the corrected box counters; run C adds the structural merge guard
and is quoted alongside it.

| Person | Reported | Error |
|---|---|---|
| east_mid | (12.50, 8.09) | 0.09 m |
| **pair_a** | (5.78, −1.91) | **0.09 m** |
| se_bay | (12.04, −17.91) | 0.10 m |
| north_aisle | (−6.10, 8.04) | 0.11 m |
| nw_aisle | (−12.98, 18.12) | 0.12 m |
| **pair_b** | (7.32, −1.90) | **0.12 m** |
| occluded_west | (−9.87, 4.41) | 0.15 m |
| Person 1 - Standing | (1.13, −0.92) | 0.15 m |
| corner_sw | (−7.86, −24.43) | 0.16 m |
| north_win | (2.00, 20.16) | 0.16 m |
| Person 2 - Walking | (−12.08, 15.15) | 0.17 m |
| south_bay | (7.19, −21.96) | 0.19 m |

**12 / 12 people reported, all within 0.19 m, no duplicates, no phantoms.**

The regression is the pair: reported at (5.78, −1.91) and (7.32, −1.90), i.e. **1.54 m
apart** — both people, at the right places, one candidate each. Under the previous
rule the same arrangement fused them into a single report in most trials. Run A
reported them at (5.75, −1.89) and (7.30, −1.93), 1.55 m apart, 0.11 m and 0.09 m:
the runs agree, so this is not a lucky draw.

Run C, with the structural guard, keeps them apart as well: (5.76, −1.91) and
(7.29, −1.88), **1.53 m apart**, with 55 and 60 sightings each — both long past
`ESTABLISHED_SIGHTINGS`, so they are exempt from merging by construction. That run
logged **no merges at all**: the support-dependent association gate absorbed every
stray before it ever became a candidate, which is what the structural rule expects.

### The tour

| | Run A | Run B | Run C (structural guard) |
|---|---|---|---|
| Waypoints reached | 104/104 | 104/104 | **104/104** |
| Failed goals | 0 | 0 | **0** |
| Spins | 104, none aborted | 104, none aborted | 104, none aborted |
| Home | 0.23 m | 0.26 m | **0.06 m** |
| Merges logged | 138 | ~140 | **0** |
| Duration | 1454 s (24:14) | 1424 s (23:44) | **1434 s (23:54)** |

Two minutes slower than the ten-person scene: twelve people mean more detections per
frame, and the detector is the slow part of the loop.

### Box accounting (run B)

The counter defect found in the audit is fixed: every box now lands in exactly one
bucket, so the printed numbers add up.

```
Person boxes: 804 seen; placed 422 (depth+lidar agreeing 342, disagreeing (lidar
used) 17, depth only 56, lidar only 7); dropped: 362 no range, 20 implausible
height; 0 had no depth image or transform.
```

422 placed + 362 no range + 20 rejected + 0 missing = **804**, which is the number of
boxes seen. Run C balances the same way: `826 seen; placed 421 (347 agreeing, 15 lidar,
51 depth only, 8 lidar only); dropped: 386 no range, 19 implausible height; 0 missing`,
and 421 + 386 + 19 + 0 = 826. Before the fix a height-rejected box was counted both in a placement
source and in the drop count, which is why the ten-person run printed "719 placed"
with components adding to 758 and a true placed count of 304. The breakdowns in
`docs/results_speed_3x.md` and `docs/results_ten_people.md` predate the fix and are
now marked as such there.

## The same scene at the faster tour (2026-12-04)

The tour is 13:44 now instead of 23:54 (`results_speed_3x.md`), and the first run at that
speed reported **15 people for 12**: a duplicate of Person 1 and one of Person 2, whose
means sat 0.60 m and 0.72 m apart from the real one, plus a phantom 4.1 m west of
Person 2. Run C above, at the old speed, reported 12 with no merges at all.

### It was not the detector rate, and not the viewpoint order

* **Not the rate.** `max_rate_hz` went 2 → 3, but the tour's sightings did not rise: pair_a
  52 and pair_b 49 against run C's 55 and 60. The faster spin absorbs the extra frames - a
  3.9 s revolution at 3 Hz holds about as many as a 6.3 s one at 2 Hz, 35-43° apart instead
  of 26-29° - so the detector never got more looks at a person, only differently spaced ones.
* **Not the order.** The first viewpoint that can see each person is the same distance away
  in both orders - Person 1 5.64 m (old) → 5.52 m (new), Person 2 5.19 m in both - and the
  person whose first look moved most (north_aisle, 3.81 → 5.38 m) produced no duplicate.

### What it was

Both duplicates are displaced **tangentially** - at right angles to the camera ray, by a
constant *angle* rather than a constant distance: 8.9° at 5.5 m (Person 1, 0.85 m) and 10.6°
at 3.6 m (Person 2, 0.72 m). A range error moves a placement along the ray; a constant angle
means the robot's *pose* was off by ~10° where those boxes were placed. The same defect at
full size ends a run: two tours at this spin rate lost AMCL by 18 m and 20.8 m
(`results_speed_3x.md`). At 1.0 rad/s the same pose error is 0.3-0.4 m, inside the
association gate - which is why run C never seeded a second candidate.

So the fix leaves the detector and the order alone and makes identity a question of
*evidence* rather than of distance:

| Rule | Value | What it settles |
|---|---|---|
| Association gate | 0.6 m + 0.075·min(n, 8) | a stray joins the person already found (unchanged) |
| Structural guard | ≥3 sightings **and** ≥2 viewpoints | two candidates that each stand for a person are never fused |
| Same spot | 0.8 m | a split whose halves drift back within 0.8 m is one person, however well supported |
| Never in one image | ≤2.0 m and no shared frame | a wider split: one person is one box per image, so two candidates that never shared an image are one person, while the regression pair 1.5 m apart are boxes in the same image and stay apart |
| Corroboration | a second viewpoint ≥1.0 m away | a pile of boxes from a single spin is that viewpoint's misplacement, not a person |
| Near range | ≥2.0 m | nearer than the plan's band a person overflows its box: the walking actor's box centre sits on a shoulder and lands up to 1.8 m to the side |

Distance alone cannot do this job: at 6-7 m one person's placements scatter by up to 1.2 m in
bearing, more than half the 1.5 m that has to keep pair_a and pair_b apart. The last two rules
are visible in the log as `New candidate %d ... (%.1f m away)`, `ignored candidate ... (one
viewpoint only)` and `Merged person ... (never in the same image)`.

### Result

One run of the scene at the faster tour, with the rules above:

* **12 / 12 reported**, worst error **0.32 m**, no duplicates, no phantoms, no ignored
  candidates.
* 103/104 waypoints reached (one goal aborted), 103 spins, home reached, **824 s (13:44)**.
* Boxes: 654 seen; placed 317 (259 depth+lidar agreeing, 6 lidar used, 45 depth only, 7 lidar
  only); dropped 290 no range, **42 too close**, 5 implausible height, 0 no transform -
  317 + 290 + 42 + 5 + 0 = 654.

The run immediately before it reported **13**, and the pair rules are why: the extra sat
1.72 m from Person 2, outside the 2.0 m fence that has to protect pair_a and pair_b, and it
was seeded by boxes taken at 1.6-2.0 m range, where the walking actor overflows its box. The
new candidate log line is what identified it, and the near-range rule is what removes it.

## Reproducing

```bash
ros2 launch gazeboenvs tb4_warehouse.launch.py headless:=True
python3 scripts/spawn_people.py             # 10 more people -> 12 in the world
scripts/tune_nav2_runtime.sh
ros2 launch search search.launch.py publish_debug_image:=false
python3 docs/experiments/check_people.py /tmp/run.log scripts/people.csv
```

`check_people.py` now takes the truth from `scripts/people.csv` plus the two original
people, so scrambling the scene does not need the checker edited.
