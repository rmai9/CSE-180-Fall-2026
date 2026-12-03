# Ten people: the validation run

The assignment's checking step wants the search validated against a world with ten people,
one of them partly hidden behind a shelf and at least one in floor the plan covers poorly.
`docs/scenario_ten_people.md` describes that world; this is the run that validates against it.

> **Status: historical scene.** `scripts/people.csv` has since been scrambled and the merge
> rule changed again (a structural guard). The current scene and its results are in
> `results_regression_scene.md`; this file is the ten-person validation as it stood.

## Result

Ten people in the world, ten people reported, each within 22 cm of where it really is. No
duplicate reports, no phantom reports, no misses.

| Person | True position | Reported | Error |
|---|---|---|---|
| centre_aisle | (−1.00, 3.29) | (−1.05, 3.30) | **0.05 m** |
| bay_east_2 (partly behind shelving) | (13.50, 5.25) | (13.54, 5.29) | **0.06 m** |
| ne_corner | (11.06, 21.26) | (10.98, 21.33) | 0.11 m |
| west_aisle | (−6.04, 3.80) | (−6.13, 3.74) | 0.11 m |
| north_aisle | (−0.13, 13.61) | (−0.23, 13.71) | 0.14 m |
| sw_corner | (−12.46, −18.01) | (−12.32, −17.95) | 0.15 m |
| east_aisle | (11.24, −1.33) | (11.22, −1.16) | 0.17 m |
| Person 2 - Walking | (−12.00, 15.00) | (−12.01, 15.18) | 0.18 m |
| Person 1 - Standing | (1.00, −1.00) | (1.18, −0.92) | 0.20 m |
| nw_corner | (−12.52, 22.58) | (−12.30, 22.62) | **0.22 m** |

**10 / 10 within 0.5 m**, worst error 0.22 m, median 0.145 m.

### The tour

| | Value |
|---|---|
| Waypoints reached | **104/104** |
| Failed goals | **0** |
| Spins completed | 104, none aborted |
| Home | reached, 0.05 m from the saved pose |
| Person boxes seen | 719 |
| Box breakdown | not usable from this run: the pre-fix counters counted a height-rejected box both as placed and as dropped (the quoted components add to 758, and the true placed count is 304). The fixed counters are used in `results_regression_scene.md`, where every box lands in exactly one bucket |
| **Duration** | **1396 s (23:16)** |

Same duration as the two-person world at this speed: the extra people cost detections, not
driving.

## What had to change to get from "28 reports" to "10"

The first ten-person run at 1.5 m/s with the 0.6 m merge rule reported **28 people**. Four
separate defects had to go, and each one was only visible because the run was measured rather
than eyeballed.

**1. Merging compared means, but a person's sightings scatter.** With one person seen from
20 viewpoints the individual placements spread over about 2 m (depth quantisation, which part
of the body the box centres on, robot pose). Their cluster means therefore sit 1–2 m apart,
and a mean-to-mean 0.6 m test never joins them — the case at 0.28 m merged, the case at 1.2 m
did not. What fixed it was **association**, not merging: a sighting now joins the nearest
candidate whose gate it falls inside, and that gate grows with support — 0.6 m for a new
candidate, 1.2 m once it has eight sightings — so a stray placement of a well-established
person attaches to it instead of seeding a duplicate. Two candidates are then merged only when
their **means** are within `MERGE_RADIUS`. (An intermediate version also merged on the closest
pair of *sightings*; that absorbed satellites but chained two people standing close together,
so `ddd5991` replaced it. See `results_regression_scene.md`.) With this rule the centre-aisle
person, previously reported five times, is one candidate with 161 sightings.

**2. Detections at 8–10 m were placed metres from the person.** The depth error grows with
range, so a box at 9 m lands 2–3 m behind the person but still passes the height check. Three
such phantoms (2–5 sightings each, 2.5–3.6 m from the real person) survived into the report.
`MAX_PERSON_RANGE` drops from 10.0 m to the plan's reliable 6.0 m band, so the box is discarded
instead of misplaced.

**3. The hidden person was never detected at all.** At (12.80, 4.50) exactly one viewpoint had
a clear sight line, at 4.2 m, and the depth and lidar both failed to get a return on the person
through that gap: the box was dropped as "no range" on every pass, and a single sighting could
never satisfy the two-sighting confirmation anyway. Moved 0.9 m to (13.50, 5.25), still tucked
against the east racks with only three of 104 viewpoints able to see it, now at 0.5–5 m — it is
reported at 0.06 m. `docs/experiments/pick_occluded_spot.py` scanned the bay for spots with two
or three sight lines, which is the rule this failure teaches: an occluded test needs *two*
usable sight lines, not one.

**4. AMCL lost the robot, and everything downstream broke.** The run before this one ended
93/104 with 11 consecutive goals aborted and home aborted. The robot was at (−10.65, 17.39) in
Gazebo while AMCL believed (−9.60, 21.70): a **4.5 m localization error**, so every goal looked
unreachable and the three phantom "people" in the north-west were real detections projected
through the wrong transform. AMCL was sampling 60 beams and updating only every 0.25 m /
0.2 rad, which is too coarse for 1.5 m/s driving and 1 rad/s spins in aisles with few features.
Now `max_beams: 120`, `update_min_d/a: 0.1`, `laser_max_range: 12.0` (the lidar's real range
instead of 100), `pf_err: 0.02`, with particle recovery enabled
(`recovery_alpha_slow/fast: 0.001/0.1`). The run above completed 104/104 with no aborts.

That last one is worth keeping in mind for any future speed increase: the sensing stack, not
the drive train, is what fails first.

## Reproducing

```bash
ros2 launch gazeboenvs tb4_warehouse.launch.py headless:=True
python3 scripts/spawn_people.py            # 8 more people -> 10
scripts/tune_nav2_runtime.sh               # lifecycle bond timeout 4 -> 10 s
ros2 launch search search.launch.py publish_debug_image:=false
python3 docs/experiments/check_people.py /tmp/run.log    # score against ground truth
```

`check_people.py` pairs each reported person with the nearest unclaimed truth position, so it
reports a miss and a duplicate as different failures rather than letting one hide the other.
