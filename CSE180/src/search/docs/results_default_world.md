# Default-world run — current depth + lidar build

One full tour of the `tb4_warehouse` default world with the 104 map-derived viewpoints
(`c0fcca3`) and the `MarkerArray` publisher (`605257e`), in the course container
(`ghcr.io/ucmercedrobotics/mrtp`, ROS Jazzy, aarch64, CPU only).

> **Status: baseline record.** This is the two-person run that exposed the duplicate reports.
> The merge rule it criticises has been replaced twice since (see
> `results_regression_scene.md` for the rule that ships, where the same two people are
> reported once each). It is kept for the failure analysis, not as current behaviour.

## Setup

```bash
# in the container, after installing the detector's build dependency
# (not in the course image): apt-get install -y ros-jazzy-onnxruntime-vendor
ros2 launch gazeboenvs tb4_warehouse.launch.py headless:=True
ros2 launch search search.launch.py        # discover + search, use_sim_time from the launch file
```

Detector: YOLOv8n ONNX at `imgsz=480`, `conf_threshold=0.5`, `max_rate_hz=2.0`, measured
247–261 ms per frame. Truth poses read from Gazebo with `gz model -m '<name>' -p` after the
run: **Person 1 – Standing (1.000, −1.000)**, **Person 2 – Walking (−12.000, 15.000)**.

## Run facts

| | |
|---|---|
| Duration, first goal → process exit | **2263 s (37 min 43 s)** |
| Waypoints | **103/104 reached, 1 failed** (94/104, `deadline expired`) |
| Spins | 103 completed |
| Return home | reached, **0.07 m** from the saved pose |
| Person boxes received | 197 |
| Placement | 151 depth+lidar agreed, **25 lidar used** (depth disagreed), 9 depth only, 5 lidar only |
| Dropped | 7 no range, 18 implausible height, **0** depth image or transform missing |
| Candidates | 6 confirmed, 1 single sighting ignored |

## Results against truth

| Candidate | Map position | Truth | Error | Sightings | Best score |
|---|---|---|---|---|---|
| 1 | (1.10, −0.84) | (1, −1) | **0.19 m** | 60 | 0.88 |
| 2 | (1.36, −0.08) | (1, −1) | 0.99 m | 2 | 0.55 |
| 3 | (1.68, −1.37) | (1, −1) | 0.77 m | 9 | 0.80 |
| 4 | (1.09, −1.61) | (1, −1) | 0.62 m | 8 | 0.76 |
| 6 | (−11.90, 15.16) | (−12, 15) | **0.19 m** | 88 | 0.93 |
| 7 | (−10.86, 15.18) | (−12, 15) | 1.15 m | 4 | 0.86 |

Both people are localised well: **0.19 m** for the dominant candidate of each, against a
0.5 m target. But each person is reported **two to four times**. If the fragments of one
person are combined (sighting-weighted), the result is two people:

| Person | Merged estimate | Error | From |
|---|---|---|---|
| 1 | (1.17, −0.96) | **0.18 m** | 4 candidates, 79 sightings |
| 2 | (−11.85, 15.16) | **0.22 m** | 2 candidates, 92 sightings |

## Failure 1 — one person reported as several (the important one)

Six candidates for two people. The association rule compares a new sighting with a
candidate's **running mean** and attaches it to the nearest one within M = 0.6 m, but it
never compares two candidates with each other. Sightings of one person therefore form
several clusters, each seeded by a sighting that was more than 0.6 m from the existing
means, and once two means are 0.6 m or more apart they both keep absorbing sightings and can
never merge. Candidates 1 and 2 are 0.28 m apart in the final output and still not merged.

This is a false-positive generator, and the grading counts false positives. The fix that
shipped does two things: association uses a gate that grows with a candidate's support, and
two candidates merge when their means are within M **and** at most one of them is already
established. The "merged" rows above were computed offline from this run's log, before that
change existed; the rule as shipped is in `results_regression_scene.md`.

The same mechanism is the reason persons 2, 4 and 7 exist at all: 2 has 2 sightings, 4 has
8, 7 has 4, all inside the same 1.5 m as the real person.

## Failure 2 — waypoint 94 hit its deadline

`Waypoint 94/104 failed (deadline expired)`. The deadline is
`30 s + 3 × straight-line distance / 0.25 m/s` (the tour speed then; `CRUISE_SPEED` is
0.75 m/s today), clamped to 120–600 s. One goal in 104 was
cancelled by it and the search continued, as designed. The waypoint was skipped, so the
floor it covered was seen only from its neighbours — the 98 % coverage figure assumes every
waypoint is reached.

## Other observations

* The **lidar override fired 25 times** (12.7 % of placed boxes): depth and lidar disagreed
  by more than 0.5 m and the lidar point was used. In the stage-3 build this branch was
  essentially untested; here it carried a quarter of the decisions, which is why its live
  test (person at the image edge, depth error 10.0 m vs lidar 0.06 m) matters.
* **0 boxes were lost to a missing transform**, which is the `spin_all()` fix holding up
  over a 38-minute run.
* 18 boxes were dropped for an implausible implied height; 7 for no range at all.
* `/people_markers` carried one sphere plus a `P<n> (<sightings>)` label per confirmed
  candidate, in `map`, updated as sightings arrived (verified with
  `ros2 topic echo /people_markers`: ids 0/1000 for candidate 1, text `P1 (56)`).

## What this run does not show

* One world, one run, one scene. No added people, no occluded person, no person placed in a
  poorly covered spot.
* The duplicates mean the "number of people found" is wrong even though the positions are
  right; nothing here tests the merge fix.
* The 103/104 result is a single sample: no repeated tours, no distribution of leg times.
