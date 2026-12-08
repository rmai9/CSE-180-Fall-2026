# 3× movement speed — what had to change, and the verification run

Goal: the 104-waypoint tour took 37 min 43 s at 0.5 m/s, which is too long for a lab
demo. Raise the robot's movement speed by 3× and check that nothing breaks.

## Four separate caps had to be lifted

The robot did **not** move at `vx_max`; three other limits sat on top of it, and each
one alone was enough to keep the speed at 0.5 m/s.

| # | Where | Before | After | Why it mattered |
|---|---|---|---|---|
| 1 | TurtleBot4 diff-drive plugin, `<max_linear_velocity>` in `nav2_minimal_tb4_description/urdf/icreate/create3.urdf.xacro` | 0.5 m/s | 1.5 m/s | Hard plant limit. `ros2 topic pub /cmd_vel {linear: {x: 1.5}}` produced odometry of **exactly 0.500 m/s**, so no Nav2 setting could go faster. Applied by `scripts/raise_sim_speed_limit.sh`. |
| 2 | `collision_monitor` / `FootprintApproach.time_before_collision` | 1.2 s | 0.4 s | The approach zone caps speed at clearance / that time. In a 0.7 m aisle that is 0.58 m/s, which is why the robot sat at ~0.54 m/s. |
| 3 | `controller_server` / `FollowPath` | MPPI, `vx_max` 0.5 | Regulated Pure Pursuit, `desired_linear_vel` 1.5 | With the two caps above lifted, MPPI still commanded only **0.51 m/s** in the aisles (measured on `/cmd_vel_nav`, the raw controller output). Its critics prefer slow trajectories near shelving. RPP drives at the desired speed unless a turn or a near-path obstacle forces slower. |
| 4 | `velocity_smoother` `max_velocity` | [0.5, 0, 2.0] | [1.5, 0, 2.0] | Would have clipped the result at 0.5 anyway. |

`search.cpp`'s `CRUISE_SPEED` (used only to size goal deadlines) moved 0.25 → 0.75 m/s to
match.

**Angular speed was deliberately not scaled in this change.** Spinning at 3× would have given
about 4 frames per revolution at 2 Hz detection against a 71.6° field of view, i.e. gaps where
a person is never imaged. A full turn still took ~6.3 s at `max_rotational_vel: 1.0`, which is
the subject of the spin work below.

## Two problems the faster robot exposed, and the fixes

**1. Spins aborted 36 times out of 59.** Nav2's spin behaviour projects a rotation
`simulate_ahead_time` (2.0 s) ahead and aborts if the sweep would touch an obstacle. At
1.5 m/s the robot stops up to 0.23 m past a waypoint (it was 0.14 m at 0.5 m/s), so the
comfort margin shrank and most spins were cancelled — and an aborted spin is a sector of the
room never seen. Fixed by setting `simulate_ahead_time: 0.0`; the live costmap check still
runs. Measured after the fix: **0 aborts in 104 spins**.

**2. Nav2 shut itself down mid-tour.** At waypoint 71 of a run,
`lifecycle_manager_navigation` reported `SERVER collision_monitor IS DOWN after not receiving
a heartbeat for 4000 ms` and shut the container down (exit -6); the remaining 34 waypoints
were skipped and the home goal was rejected. Cause: a CPU spike (Gazebo + 2 Hz ONNX
inference) during a spin starved the bond heartbeat. The managers take their parameters from
`nav2_bringup`, so a section in `nav2_params_wh_tb4.yaml` is ignored (verified — still 4.0),
but `ros2 param set` works: `scripts/tune_nav2_runtime.sh` raises it to 10 s. The verification
run below also used `publish_debug_image:=false` to cut load.

## Verification run

Same default world, same 104 waypoints, same detector (YOLOv8n, `imgsz=480`, conf 0.5, 2 Hz),
after all four caps and both fixes.

| | 0.5 m/s (first run) | 1.5 m/s (this run) | Change |
|---|---|---|---|
| Measured speed | 0.50 m/s | **1.50 m/s** | **3.0×** |
| Waypoints reached | 103/104 | **104/104** | — |
| Failed goals | 1 (deadline) | **0** | — |
| Spins completed | 103 | **104** | — |
| Aborted spins | 0 | **0** (36 before the fix) | fixed |
| Home reached | 0.07 m | 0.40 m | within tolerance |
| Person boxes seen | 197 | 116 | — |
| Box breakdown | not usable | not usable | recorded by the pre-fix counters, which counted a height-rejected box both as placed and as dropped. See `results_regression_scene.md` for a breakdown that adds up. |
| **Tour duration** | 2263 s (37:43) | **1397 s (23:17)** | **−38 %** |
| Per waypoint | 21.8 s | **13.4 s** | 1.6× |

## Why the tour is only 38 % shorter, not 3×

Only the driving part got faster. Each waypoint also cost a mandatory ~6.3 s full turn plus
2–4 s of Nav2 goal handling, and that change did not touch them: 104 × 6.3 s ≈ 11 min of the
23 min is spinning. Driving dropped from ~25 min to ~8 min. The spin is the next section.

The remaining lever was the spin (halving it to 3.2 s would save ~5 min but leaves ~6 frames
per revolution at 2 Hz). Raising the detector rate is the other option, at proportional CPU
cost — and CPU is what tripped the bond timeout. Both were taken; see the next section.

## The spin and the approach: 23:54 becomes 13:44

The tour above is dominated by what does *not* scale with `vx_max`: a full turn at every
waypoint (7.58 s at `max_rotational_vel: 1.0`) and a fixed ~3 s per goal spent crawling the
last 0.8 m at 0.4 m/s. Raised in `MRTP/src/gazeboenvs/params/nav2_params_wh_tb4.yaml`:

| Parameter | Before | After | Why |
|---|---|---|---|
| `FollowPath.max_rotational_vel` | 1.0 | 2.5 | the spin is 7.58 s of every 13.4 s waypoint |
| `FollowPath.rotational_acc_lim` | 3.2 | 4.5 | reaches 2.5 rad/s in half a second |
| `velocity_smoother.max_velocity` (z) | 2.0 | 2.5 | would have clipped the spin |
| `velocity_smoother.max_accel` | 3.2 | 4.5 | same |
| `general_goal_checker.yaw_goal_tolerance` | 0.25 | 3.15 | the robot spins a full turn on arrival anyway, so the 0.25 rad requirement only bought a micro-spin before it |
| `FollowPath.min_approach_linear_velocity` | 0.4 | 0.9 | the last 0.8 m no longer crawls |
| `FollowPath.approach_velocity_scaling_dist` | 0.8 | 0.25 | same |
| `FollowPath.rotate_to_heading_angular_vel` | 1.8 | 3.0 | |
| `FollowPath.rotate_to_heading_min_angle` | 0.785 | 1.2 | |

`discover`'s `max_rate_hz` went 2.0 → 3.0 for the same reason: at 2.5 rad/s, 2 Hz samples
every 71.6°, exactly the frame width. The viewpoint order was re-derived as well, with 2-opt
on free-space path length instead of the cord (`docs/experiments/order_tour.py`): 428.6 m →
336.1 m, because a straight line between two viewpoints can cross a shelf row.

One run of the 12-person scene with all of it (2026-12-04; 103 of 104 waypoints reached, one
goal aborted):

| | run D (before) | this run |
|---|---|---|
| Spins | 789 s, 7.58 s each | 406 s, 3.94 s each |
| Driving | 681 s, 6.55 s per leg | 400 s, 3.88 s per leg |
| Home | — | 1.2 s |
| **Tour** | **1434 s (23:54)** | **824 s (13:44)** |
| People | 12/12 | **12/12, worst 0.32 m** |

Spin and drive are now of equal size, so neither dominates: the remaining ~4 s per waypoint is
Nav2 goal handling. The detection side of this run is in `results_regression_scene.md`.

**2.5 rad/s is where localization starts to fail.** Two tour runs at this rate lost the AMCL
pose mid-tour - at waypoint 61 and at waypoint 70, with the robot believing itself 18 m and
20.8 m away from where Gazebo had it - after which every goal was unplannable and the run had
to be restarted. The same defect at a tenth of the size is what put two extra "people" in the
first fast run (`results_regression_scene.md`). If repeats show it more often, the first thing
to try is 2.0 rad/s: about 1 s more per waypoint, ~1.7 min on the tour.

### Can a smaller viewpoint set shorten the tour?

> **Superseded.** The coverage figures in this section are too low: the 720 rays used here step
> over about half of the floor cells. Counted per cell, the 104 viewpoints cover 100 %, and 53
> stops with partial sweeps are enough. The AMCL losses blamed on the spin rate above were
> collisions. See `results_partial_sweeps.md`.

The viewpoint count, not their arrangement, sets the floor of the tour: each viewpoint costs one
full spin plus one Nav2 goal, and the aisle path between them cannot follow the straight line from
one to the next. `docs/experiments/tour_opt.py` prices that trade-off. It rebuilds the same floor
model as `coverage_plan.py` (1074.6 m² of reachable floor on a 0.30 m grid, 2–6 m viewing band,
71.6° field of view, line of sight), generates candidates on the same 0.45 m lattice (5515 of
them), runs a greedy set cover to a requested coverage, repairs so every person in
`scripts/people.csv` plus the two shipped people keeps two viewpoints at least 1.0 m apart — the
corroboration rule in `search.cpp` — prunes redundant poses, and orders the survivors with one
Dijkstra/2-opt pass, using the measured 3.94 s per spin and 1.19 s per aisle metre.

Run on the shipped table it reproduces it exactly — 104 viewpoints, 98.0 % of 1074.6 m², 336.1 m
of aisle path — and estimates 809 s against the 838 s measured, so the per-person view counts it
reports (pair_a 7, pair_b 8, se_bay 6, east_mid 4, north_win 4, nw_aisle 4, south_bay 6,
north_aisle 6, occluded_west 3, corner_sw 3) are the plan's own.

| Coverage | Viewpoints | Aisle path | Weakest person | Estimated tour | Saving |
|---|---|---|---|---|---|
| 98.0 % (shipped) | 104 | 336.1 m | 3 views | 809 s | — |
| 98.0 % | 95 | 363.5 m | 3 views | 807 s | 31 s |
| **96.1 %** | **82** | **339.9 m** | **3 views** | **727 s** | **111 s** |
| 94.1 % | 73 | 343.3 m | 2 views | 696 s | 142 s |
| 92.3 % | 67 | 328.4 m | 2 views | 655 s | 183 s |
| 90.5 % | 62 | 318.5 m | 2 views | 623 s | 215 s |

100 % coverage needs 135 viewpoints, and 95 at 98 % saves almost nothing: the greedy cover pays
for the dropped poses with a *longer* path, which cancels the spins it removes. The useful range
is 82 to 62, i.e. 1.8 to 3.6 minutes, and below 94 % the weakest person falls to two viewpoints —
one missed detection from being lost — so 82 viewpoints at 96.1 % is the only point worth running
seriously: −111 s (−13 %) with every person still on three or more viewpoints.

**Not adopted.** The 82-viewpoint plan (`tour_opt.py --step 0.45 --target 0.96 --write` rewrites
the table) is a 13 % tour for 1.9 points of floor, but three attempts to validate it end to end
failed for reasons outside the plan: one run was caught by the host suspending mid-tour, after
which Nav2's container aborted in ImageMagick (`Magick: abort due to signal 11`) while configuring
`docking_server` and the respawned nodes never re-activated, so every remaining goal was rejected;
two clean restarts (24 and 55 of 82 waypoints) ended with AMCL adrift — `planner_server` could not
plan from the pose it believed, e.g. (-4.61, 21.84) — and the rest of the goals timed out.

Those runs did measure one thing cleanly: the cost of a waypoint. On the 55-waypoint segment the
spins averaged **6.5 s** and the drives **7.7 s**, against 3.94 s and 3.88 s in the run above, so
the simulator was turning over roughly half real time that day and wall-clock tour times from it
are not comparable with the table. Within that run nothing about the plan misbehaved: no duplicate
people and no phantoms over the 55 waypoints covered, and the one candidate it ignored
(occluded_west) was a viewpoint whose corroboration had not been visited yet.

So the shipped table stays at 104 viewpoints. The change is one command away once a full
validation run is possible.

## Note on placement in the repo

Caps 1 and the bond timeout live in installed ROS packages, not in the workspace, so they are
applied by scripts (`scripts/raise_sim_speed_limit.sh`, `scripts/tune_nav2_runtime.sh`) and
must be re-run after recreating the container. Caps 2–4 are in
`MRTP/src/gazeboenvs/params/nav2_params_wh_tb4.yaml`, which is part of the project; note that
`gazeboenvs` has to be rebuilt (`colcon build --packages-select gazeboenvs`) for the launch to
pick up parameter changes, since it loads the installed copy.
