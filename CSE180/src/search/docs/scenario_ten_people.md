# The ten-person test scenario

The assignment's checking step asks for more people than the two in the default world:
"add more people yourself, using Fuel person models from Gazebo's resource spawner,
including one partly hidden behind a shelf. Also place one person in an area your waypoints
cover poorly." This is that world: **ten people**, two from `warehouse.sdf` and eight added.

> **Status: superseded by the twelve-person scene.** `scripts/people.csv` has since been
> scrambled — ten spawned people in different areas, including a pair standing 1.50 m apart —
> and the current scene, with its results, is in `results_regression_scene.md`. The coordinates
> below are the record of this first validation, not the current scene.

## The people

| # | Name | Map position | Model | Why it is here |
|---|---|---|---|---|
| 1 | Person 1 - Standing | (1.00, −1.00) | `MaleVisitorOnPhone` | already in `warehouse.sdf` |
| 2 | Person 2 - Walking | (−12.00, 15.00) | `plateau/Casual female` | already in `warehouse.sdf` |
| 3 | east_aisle | (11.24, −1.33) | male | east aisle, 17 m from either original viewpoint |
| 4 | ne_corner | (11.06, 21.26) | female | **corner the old plan misses**: 21.3 m from the nearest of the two original viewpoints, well beyond the 6.5 m detection range |
| 5 | sw_corner | (−12.46, −18.01) | male | south-west corner |
| 6 | nw_corner | (−12.52, 22.58) | female | north-west corner |
| 7 | centre_aisle | (−1.00, 3.29) | male | open centre of the warehouse |
| 8 | west_aisle | (−6.04, 3.80) | female | west aisle |
| 9 | north_aisle | (−0.13, 13.61) | male | north aisle |
| 10 | bay_east_2 | (13.50, 5.25) | female | **partly behind shelving**: only three of 104 viewpoints can see it |

Positions were not guessed. `docs/experiments/people_coverage.py` reads the `WAYPOINTS`
table out of `src/search.cpp` and, for each candidate position, ray-marches the occupancy map
to count how many viewpoints see it inside the 2–6 m band:

```
east_aisle      nearest 0.9 m   covered by 5 viewpoint(s)
ne_corner       nearest 0.9 m   covered by 5 viewpoint(s)
sw_corner       nearest 1.3 m   covered by 6 viewpoint(s)
nw_corner       nearest 1.2 m   covered by 5 viewpoint(s)
centre_aisle    nearest 1.1 m   covered by 5 viewpoint(s)
west_aisle      nearest 0.4 m   covered by 4 viewpoint(s)
north_aisle     nearest 0.4 m   covered by 3 viewpoint(s)
bay_east_2      nearest 0.5 m   covered by 3 viewpoint(s)
```

`bay_east_2` is the occluded case: from 101 of the 104 viewpoints the shelving blocks it. It was
first placed at (12.80, 4.50), where exactly one viewpoint had a clear line of sight, at 4.2 m —
and there the depth and lidar never got a return on the person, so it was never detected once,
let alone twice. An occluded placement needs *two* usable sight lines to be a fair test of the
detector, so it moved 0.9 m against the east racks to (13.50, 5.25), where three viewpoints see
it at 0.5–5 m. A position behind the east racks at (13.70, −15.00) was rejected outright because
nothing sees it at all, which would test nothing but the miss.

## How they are added

`warehouse.sdf` lives in an installed ROS package, so people are created at run time through
Gazebo's `/world/warehouse/create` service by `scripts/spawn_people.py`, which reads
`scripts/people.csv`. The script passes `sdf_filename` (a generated file per person) rather
than inline `sdf` text: the text-format request parser rejects an inline SDF string because
of its quotes, and every create fails with `Unable to create request of type
[gz.msgs.EntityFactory]`.

```bash
ros2 launch gazeboenvs tb4_warehouse.launch.py headless:=True
python3 scripts/spawn_people.py          # 10/10 created (8 at the time of this run)
scripts/tune_nav2_runtime.sh             # lifecycle bond timeout 4 -> 10 s
ros2 launch search search.launch.py publish_debug_image:=false
```

Verified in the running world with `gz model -m <name> -p`, all ten present at the poses in
the table:

```
Person 1 - Standing -> [1.000000 -1.000000 0.000000]
Person 2 - Walking  -> [-12.000000 15.000000 0.000000]
east_aisle          -> [11.240000 -1.330000 0.010000]
ne_corner           -> [11.060000 21.260000 0.010000]
sw_corner           -> [-12.460000 -18.010000 0.010000]
nw_corner           -> [-12.520000 22.580000 0.010000]
centre_aisle        -> [-1.000000 3.290000 0.010000]
west_aisle          -> [-6.040000 3.800000 0.010000]
north_aisle         -> [-0.130000 13.610000 0.010000]
bay_east_2          -> [13.500000 5.250000 0.010000]
```

`gz model --list` does not show run-time created entities (it reports the SDF tree), so the
per-model query above is the check that counts.

## What to expect

Ten people is a much harder scene than two: the two in the original world sit in open space
with five or more sight lines, while three of the new ones are in corners where the robot
approaches from a single aisle. The `bay_east_2` person is the case most likely to be
missed or misplaced, because a single sighting is not enough to confirm a person and its
depth median can land on the shelving in front rather than on the person.
