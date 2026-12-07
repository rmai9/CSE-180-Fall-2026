# Work and experimentation since `c0fcca3`, with a fresh compliance audit

**Range:** `c0fcca3` (the 104-viewpoint tour against the two-person default world) → `29a2e83`
(HEAD at the time of writing), 17 commits, 25 files, +2404 / −272 lines.
**Package:** `CSE180/src/search` (plus `MRTP/src/gazeboenvs/params/nav2_params_wh_tb4.yaml`).
**Audit input:** `docs/assignment.txt`, unchanged since it was added.

The range splits into four pieces of work — a speed investigation, a correctness investigation
of person identity, the test scenes that made either measurable, and an unfinished study of
whether the tour needs 104 viewpoints at all — plus the tooling and documentation each one
needed.

## 1. Starting point (`c0fcca3`)

The tour took **37 min 43 s** (2263 s) at 0.5 m/s, visiting 104 map-derived viewpoints with a
full turn at each, and reported both people in the default world within 0.19 m — as five or six
separate "people", because the merge rule could not join two candidates with each other. Every
number in this document is measured against that baseline.

## 2. Speed: 37:43 → 23:17 → 13:44

`8ac3918` (three caps), `64de0ae` (spin and approach), both re-measured in
`docs/results_speed_3x.md`.

Raising the robot's speed was not one parameter. Four separate limits sat on top of the wheel
speed, and each one alone kept it at 0.5 m/s:

| # | Where | Before → after | Why it mattered |
|---|---|---|---|
| 1 | `<max_linear_velocity>` in the installed TB4 URDF | 0.5 → 1.5 m/s | hard plant limit; commanded 1.5 produced exactly 0.500 m/s odometry |
| 2 | `collision_monitor` / `time_before_collision` | 1.2 → 0.4 s | caps speed at clearance / that time: 0.58 m/s in a 0.7 m aisle |
| 3 | `controller_server` / `FollowPath` | MPPI → RPP | MPPI commanded 0.51 m/s in the aisles even with the caps lifted |
| 4 | `velocity_smoother` `max_velocity` | 0.5 → 1.5 m/s | would have clipped the result anyway |

Two defects surfaced at speed and were fixed: Nav2's spin aborted **36 of 59** times
(`simulate_ahead_time` 2.0 → 0.0; then 0 aborts in 104 spins), and Nav2 shut the whole stack
down mid-tour at waypoint 71 when a CPU spike starved the lifecycle bond (`bond_timeout` 4 → 10 s
via `scripts/tune_nav2_runtime.sh`, since the parameter lives in `nav2_bringup` and is ignored in
the yaml). Result: **23:17** (1397 s), 104/104 waypoints, 0 failed goals.

The second round attacked the parts that do not scale with `vx_max`: the full turn at every
waypoint (7.58 s) and the ~3 s crawl into each goal. `max_rotational_vel` 1.0 → 2.5 rad/s, the
approach speed 0.4 → 0.9 m/s, `yaw_goal_tolerance` 0.25 → 3.15 rad (the robot spins a full turn
on arrival regardless), the detector's rate limit 2 → 3 Hz so a 2.5 rad/s spin still samples more
than once per 71.6° field of view, and the viewpoint **order** re-derived on real aisle distance
instead of the straight line: 428.6 → 336.1 m. Result: **13:44** (824 s), with spins at 3.94 s and
legs at 3.88 s instead of 7.58 s and 6.55 s.

Cost of the faster spin, recorded and not fixed: two tours at 2.5 rad/s lost AMCL mid-tour (18 m
and 20.8 m of pose error). The documented fallback is 2.0 rad/s, about 1 s more per waypoint.

## 3. Correctness: one person is one report

`e498ed2`, `dddd991`, `6494099`, `12791df`, `20cfcc5`, `f8a8e3d`; findings in
`docs/results_regression_scene.md`.

Four successive rules, each one forced by a failure:

1. **Candidate-to-candidate merging** (the `c0fcca3` gap): two candidates whose means are within
   M = 0.6 m are joined. `e498ed2`.
2. **A structural guard** so the regression pair cannot be fused: merging requires that at most
   one of the two candidates already has three sightings. `6494099`.
3. **Box accounting**: a height-rejected box was counted both as placed and as dropped; every box
   now lands in exactly one bucket, and the totals add up (804 = 422 + 362 + 20; 826 = 421 + 386
   + 19). `20cfcc5`.
4. **Evidence instead of distance** (`f8a8e3d`). At the fast tour the first twelve-person run
   reported 15 people: one duplicate of each original person, displaced at right angles to the
   camera ray by a constant *angle* (8.9° at 5.5 m, 10.6° at 3.6 m), i.e. a robot pose error of
   ~10° where those boxes were placed — the same defect that ends a run with an 18 m AMCL jump.
   Distance cannot separate a person from itself when one person's placements scatter by more than
   a metre, so identity is now decided on evidence:

| Rule | Value | What it settles |
|---|---|---|
| Association gate | 0.6 m + 0.075·min(n, 8) | a stray joins the person already found |
| Same spot | 0.8 m | a split whose halves drift back together is one person |
| Never in one image | ≤ 2.0 m and no shared frame | one person is one box per image; the 1.50 m pair are boxes in the same image |
| Corroboration | a second viewpoint ≥ 1.0 m away | a pile of boxes from one spin is that spin's misplacement, not a person |
| Near range | ≥ 2.0 m | nearer than the plan's band a person overflows its box and lands up to 1.8 m sideways |
| Confirmation | 2 sightings, both corroborated | a single sighting is not a person |

Ignored candidates are now printed with their position, sightings and reason (`ignored candidate
11: map x=-9.71 y=4.59, 6 sightings (one viewpoint only)`), and person ids are stable across
merges for the spheres and the final report.

## 4. Test scenes and the tools that placed them

`caf3589` (eight added people), `3fc0c5b` (find the hidden one), `605257e` (MarkerArray) and
`0f72ea0` (the baseline record). None of the added people were placed by hand: `people_coverage.py` ray-marches the occupancy map from the
`WAYPOINTS` table and counts how many viewpoints see a candidate inside the 2–6 m band, so
`pick_occluded_spot.py` and `spot_scan.py` could find an "occluded but coverable" spot and the
1.50 m regression pair where weak coverage could not mask a fusion.

| Scene | People | Reported | Worst error | Duplicates / phantoms | Duration |
|---|---|---|---|---|---|
| Default world (`c0fcca3` build) | 2 | 6 candidates | 0.19 m | 4 duplicates | 37:43 |
| Ten people, new merge rule | 10 | **10/10** | 0.22 m | 0 | 23:16 |
| Twelve people, run B | 12 | **12/12** | **0.19 m** | 0 | 23:44 |
| Twelve people, run C (structural guard, 0 merges) | 12 | **12/12** | 0.21 m | 0 | 23:54 |
| Twelve people, fast tour (`f8a8e3d`) | 12 | **12/12** | 0.32 m | 0 | 13:44 |

The 1.50 m pair is the point of the last three runs: reported 1.53–1.55 m apart, one candidate
each, in three independent runs. `check_people.py` scores any log against `scripts/people.csv`
plus the two original people, so a miss and a duplicate are reported separately.

## 5. The viewpoint-count study (not shipped)

`29a2e83`, `docs/experiments/tour_opt.py`, section "Can a smaller viewpoint set shorten the tour?"
in `docs/results_speed_3x.md`.

The aisle path is geometry-bound — it stays between 318 m and 364 m for any plan from 62 to 104
viewpoints — so count, not placement, sets the floor of the tour: 104 mandatory spins are 406 s of
the 838 s tour. `tour_opt.py` prices that trade-off on the same floor model as
`coverage_plan.py` (1074.6 m², 0.30 m grid, 2–6 m band, 71.6° FOV, line of sight), with the
per-person corroboration rule enforced in the cover itself, and reproduces the shipped table
exactly (104 viewpoints, 98.0 %, 336.1 m, 809 s estimated against 838 s measured).

| Coverage | Viewpoints | Aisle path | Weakest person | Estimate | Saving |
|---|---|---|---|---|---|
| 98.0 % (shipped) | 104 | 336.1 m | 3 views | 809 s | — |
| 98.0 % | 95 | 363.5 m | 3 views | 807 s | 31 s |
| 96.1 % | 82 | 339.9 m | 3 views | 727 s | 111 s |
| 94.1 % | 73 | 343.3 m | 2 views | 696 s | 142 s |
| 90.5 % | 62 | 318.5 m | 2 views | 623 s | 215 s |

100 % coverage needs 135 viewpoints. Below 94 % the weakest person drops to two viewpoints — one
missed detection from being lost — so 82 viewpoints at 96.1 % is the only point worth taking:
−111 s for 1.9 points of floor. It is **not** shipped, because three end-to-end validation
attempts failed for reasons outside the plan (one host suspend mid-tour; one Nav2 container abort
in ImageMagick while configuring `docking_server`; two runs where AMCL was adrift and the goals
timed out). `search.cpp` keeps the 104-viewpoint table; `tour_opt.py --step 0.45 --target 0.96
--write` regenerates the alternative in one command.

## 6. Reproducibility and findings that are not code

`82478f0` made the README say what a fresh clone needs, because four things live outside the
repository: `ros-jazzy-onnxruntime-vendor` (not in the course image), a `gazeboenvs` rebuild
(the launch loads the *installed* parameters), `raise_sim_speed_limit.sh` (the URDF speed cap is
an installed package), and `tune_nav2_runtime.sh` (bond timeout, applied to a running Nav2).
`spawn_people.py` creates the scene through `/world/warehouse/create` because `warehouse.sdf` is
installed too.

Operational traps found and recorded while running all of the above:

* A second `ros_gz_bridge` left over from an earlier launch keeps publishing `/clock` and TF; the
  robot then never appears in TF, Nav2 times out on `base_link` and never activates. Check
  `ros2 topic info /clock --verbose` (one publisher) and `ps` before every run.
* `pkill -f` with a pattern that also matches the invoking shell kills the shell; kill by PID.
* The search process exits with `-6` (SIGABRT) after printing its report: rclcpp shutdown order,
  after the results are printed, not a crash during the tour.

## 7. Compliance audit — fifth pass, `29a2e83`

**Method:** every requirement in `docs/assignment.txt` read against the source, the launch file
and the preserved run records; `colcon build --packages-select search` re-run after the last source
change (exit 0, `Finished <<< search [1min 51s]`), and no source file has changed since;
`tour_opt.py` re-run to confirm the numbers it is quoted for.
No simulation was run for this audit; the accuracy figures are the repository's recorded runs.

**Scores:** spec **8/10**, design **6/10**, correctness **7/10**, quality **5/10**.

### Requirement by requirement

| Assignment requirement | Status | Evidence |
|---|---|---|
| Package `search` in the CSE180 workspace; a separate `detector` package only if the detector is Python | **pass** | `search` is C++; the detector (`discover`) is a second node in the same package, so no Python package is required |
| Explore the system first: topics, types, encodings, frames, intrinsics, pinhole, depth units and invalid value | **pass** | README B/C: 320×240 `rgb8` + `32FC1`, `fx=fy=221.765`, `cx=160`, `cy=120`, HFOV 71.6°, depth in metres with `+inf` invalid |
| Optical-frame axes and why they differ | **pass** | README C "Mounting transform" (`q = (−0.5, 0.5, −0.5, 0.5)`, z forward, x right, y down) |
| Nav2 action servers and the Navigator methods needed | **pass** | README C "Navigator": `WaitUntilNav2Active`, `GoToPose`, `Spin`, `IsTaskComplete`, `GetResult`, `CancelTask` |
| Both original people located for testing | **pass** | (1, −1) and (−12, 15), read from Gazebo and checked against the map |
| Step 4: sequence of waypoints, possible spin at each, hardcoded, choice explained, picture | **pass** | 104-entry `WAYPOINTS` table; `coverage_plan.py` derives it (98.0 % of 1074.6 m² within 2–6 m); `coverage_plan.png`; explanation in README A and `results_speed_3x.md` |
| Step 5: detector node, `Detection2DArray`, header copied exactly, person class only, threshold chosen and justified, rate-limited | **pass** | `discover.cpp`: YOLOv8n ONNX, `imgsz=480`, class 0, `conf_threshold=0.5`, `max_rate_hz=3.0`, header copied verbatim; threshold justification from measured false positives (chairs at 0.30–0.43) in README D.8 |
| Step 5: measure the range at which detection is reliable | **pass** | README D.7: person 1 to 6.5 m front / 7.5 m side, person 2 to 9.5 m; misses below 2.0 m; the plan's band is 2–6 m |
| Step 6: Navigator, detections + depth + CameraInfo subscriptions, tf2 buffer, median of the central box, pinhole back-projection, transform at the image stamp | **pass** | `search.cpp` `project_detections()`; depth median over the central 50 % × 30 %; transform at the image stamp with a bounded lookup |
| Step 6: merging with M = 0.6 m and a running mean; ignore single detections | **pass with a documented deviation** | M = 0.6 m is the base of the association gate, which grows to 1.2 m with support, and merging is gated structurally (see 3 above); one sighting is never a person |
| Step 6: `MarkerArray` live while searching | **pass** | `/people_markers`, one sphere plus a label per confirmed person |
| Step 6: return to the start pose and print each person with its coordinates and detection count | **pass** | `Home goal …`, `person N: map x=… y=…, S sightings, best score …` |
| `use_sim_time` on every node | **pass** | launch file sets it for both nodes |
| Checking: default world, both people within ~0.5 m | **pass** | 0.19 m and 0.19 m (`docs/results_default_world.md`) |
| Checking: add people, one partly behind a shelf, one in poorly covered floor | **pass** | `occluded_west` (−9.75, 4.50) behind the west racks; `corner_sw` (−8.00, −24.50); 10/10 and 12/12 |
| Submission: zipped workspace | **not checkable here** | outside the repository |
| Submission: report of at most 2 pages (step-3 answers, waypoints with a picture, detector/threshold/range, truth table, one failure) | **fail** | no report exists; `docs/` holds 2,205 lines of development records, which is not a 2-page submission |
| Gradeable properties: number found, position accuracy, no false positives, waypoint coverage | **pass** | 12/12, worst 0.32 m at the fast tour, no duplicates or phantoms in the last four runs, 98.0 % of reachable floor within the viewing band |

### Findings

**F1 — The RViz labels still use the loop index, not the person id.** `publish_markers()` sets
`sphere.id = c.id` but `label.id = i + 1000` and `label.text = "P" + (i + 1)`
(`src/search.cpp:697`, `714`, `721`). In runs where merges produce gaps in the id sequence (id 3
never confirmed, ids 1, 2, 4, 5 …), the sphere and the label of one person carry different ids and
RViz reads `P1…P12` while the log says `person 4`. Two lines to fix; `/people_markers` is a named
deliverable, so this is visible in the demo.

**F2 — The two-page submission report does not exist.** Everything it needs is measured and in
the repository: step-3 answers (README B/C), the plan with `coverage_plan.png`, threshold 0.5 with
its false-positive evidence, the truth tables of section 4, and the `spin_some()` → `spin_all()`
failure. This is the only graded artefact still missing.

**F3 — The merge rule deliberately deviates from the literal M = 0.6 m.** The gate grows with
support and merging needs a structural guard, because the literal rule fused two people standing
1.50 m apart and, at the fast tour, split one person into two. The behaviour is better and is
demonstrated, but the submission has to state the deviation and its reason, or a grader comparing
against the assignment will read it as non-compliance.

**F4 — Per-candidate scatter is still never measured.** The identity rules rest on distance
thresholds whose safety margin is argued, not measured: nothing logs how far one person's
placements spread around its mean. A single RMS line per candidate in the final report would turn
the argument into evidence. Open since the previous audit.

**F5 — Documentation volume.** 2,205 lines of markdown (README 873, `discover_plan.md` 585, four
run records 478, one scene 92, experiments 77) for a deliverable that asks for two pages. The
volume is what makes the results traceable, but it is also where contradictions survive: the
scores and the "which rule ships" statements have needed correcting in three separate commits.

**F6 — The 82-viewpoint plan is documented but unvalidated.** Section 5 states the estimate and
the reasons a full run was not obtained; `search.cpp` still carries the 104-viewpoint table, so
nothing shipped depends on it. Worth saying explicitly in the submission so the -111 s is not read
as a measured result.

### What to do before submission

1. **Write the two-page report** (F2) from the existing material. That is the only graded item
   missing.
2. **Fix the label ids** (F1): `label.id = c.id + 1000;` and `label.text = "P" + std::to_string(c.id)`.
3. **Add one scatter line per candidate** to the final report (F4), so the merge thresholds have
   measured margins rather than argued ones.
4. **State the M = 0.6 m deviation and the corroboration rule** in the submission report (F3).

### Scope and limits of this audit

* Source, launch file, parameters and preserved logs were read; the package was rebuilt; the
  offline planner was re-run. No simulation, no RViz, no new run.
* Accuracy figures are the repository's recorded runs. No run was repeated for this audit, and the
  two failures of the day's validation attempts (section 5) mean the current build has **not**
  completed a full tour since `f8a8e3d` was verified — the 104-viewpoint table is unchanged and
  was the one that ran then, but a fresh full run before the demo is still worth doing.
* Team size cannot be verified from the repository. AI assistance is explicitly permitted by the
  assignment, and nothing here violates that policy.
