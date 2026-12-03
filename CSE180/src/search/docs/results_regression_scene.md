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
   within `MERGE_RADIUS` (0.6 m). Nothing else.

The previous version also merged candidates whose individual *sightings* came within
0.6 m. That absorbed strays but it chained: with the ~0.35 m scatter the earlier runs
show, two different people 1.5 m apart had sightings that touched, so they collapsed
into one candidate in most arrangements. Strays are now prevented at association time
instead, which lets the merge rule stay strict — two people 1.5 m apart keep means
1.5 m apart and cannot be merged however their placements scatter.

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

| Person | Reported | Error |
|---|---|---|
| east_mid | (12.48, 8.03) | 0.04 m |
| north_aisle | (−6.05, 8.02) | 0.05 m |
| **pair_b** | (7.30, −1.93) | **0.09 m** |
| se_bay | (12.03, −17.90) | 0.10 m |
| **pair_a** | (5.75, −1.89) | **0.11 m** |
| occluded_west | (−9.86, 4.41) | 0.14 m |
| corner_sw | (−7.86, −24.47) | 0.14 m |
| Person 1 - Standing | (1.11, −0.90) | 0.15 m |
| south_bay | (7.16, −21.96) | 0.16 m |
| Person 2 - Walking | (−12.08, 15.15) | 0.17 m |
| nw_aisle | (−12.87, 18.11) | 0.17 m |
| north_win | (1.98, 20.20) | 0.20 m |

**12 / 12 people reported, all within 0.20 m, no duplicates, no phantoms.**

The regression is the pair: reported at (5.75, −1.89) and (7.30, −1.93), i.e. **1.55 m
apart** — both people, at the right places, one candidate each. Under the previous
rule the same arrangement fused them into a single report in most trials.

### The tour

| | Value |
|---|---|
| Waypoints reached | **104/104** |
| Failed goals | **0** |
| Spins | 104, none aborted |
| Home | reached, 0.23 m from the saved pose |
| Duration | **1454 s (24:14)** |

Two minutes longer than the ten-person scene: twelve people mean more detections per
frame, and the detector is the slow part of the loop.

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
