# Partial sweeps: 13:32 becomes 6:43

The tour spent half its time spinning: 104 full turns, 417 s of 813 s. This change halves the
stops, turns only where something is still unseen, and fixes three faults found on the way.

## Why the tour had 104 full turns

* **The old planner undercounted.** `coverage_plan.py` marches 720 rays and counts the 0.03 m
  cells they hit. At 6 m the rays are 0.05 m apart and miss about half of the sampled floor (309
  of 561 visible cells from viewpoint 1). Counted per cell, the 104 viewpoints covered 100 % of the
  floor, not 98 %.
* **It ignored the drive.** The detector runs while the robot moves. Driving the tour with no spin
  at all already shows 94 % of the floor.
* **A full turn is 300°, not 360°.** The camera is 71.6° wide.

`docs/experiments/sweep_plan.py` plans with all three, and asks for what the search needs: each
piece of floor seen from **two** camera positions ≥ 1.0 m apart, since a candidate seen from one
place only is not reported. `search.cpp` now credits sightings to the camera's actual position,
not to the waypoint being served, so looks taken while driving count.

## Runs

Same machine (i9-10900K, software rendering), headless, real-time factor 1.0.

| | Pilot world, before (`cecdeeb`) | Pilot world, after | 12 people, after |
|---|---|---|---|
| Tour | 813 s (13:32) | **403 s (6:43)** | **395 s (6:35)** |
| Stops reached | 104/104 | 53/53 | 53/53 |
| Spinning | 417 s | 106 s | 102 s |
| People found | 3/3 | 3/3 | 12/12 |
| Worst error | 0.17 m | 0.25 m | 0.22 m |
| False reports | 0 | 0 | 0 |
| Floor seen once / from two places | 100 % / 99.9 % | 99.96 % / 99.33 % | 99.85 % / 98.97 % |

The last row is measured, not planned: the robot's true Gazebo pose, sampled at the detector's
rate, scored with `sweep_plan.py --track`.

Pilot world, after:

| Person | Truth | Estimate | Error | Sightings |
|---|---|---|---|---|
| 1 | (-5.50, -12.00) | (-5.51, -12.01) | 0.01 m | 16 |
| 2 | (10.00, 20.00) | (9.75, 20.05) | 0.25 m | 36 |
| 3 | (11.00, -9.00) | (10.98, -8.95) | 0.05 m | 22 |

The detector's limit went from 3 to 5 Hz, because each person is now in view for less time.

## Faults found and fixed

**AMCL was lost because the robot was jammed, not because it spun fast.** In a 12-person run the
robot stopped dead against `north_aisle` while its wheels kept turning; odometry ran on and AMCL
followed it. Gazebo's *Casual female* collides as a 0.76 m wide box, but the lidar sees only the
legs, so Nav2 passed too close. Obstacles were also marked only within 2.5 m on a 1 Hz map, too
late at 1.5 m/s. The global costmap now uses 6 m, 3 Hz, a 0.30 m radius and 1.1 m of inflation.
"Collision ahead" events in that scene: 124 before, 0 after.

**The local costmap was not configured.** `8ac3918` deleted the `local_costmap:` header with the
MPPI block, so Nav2 used its defaults, including a 0.10 m robot radius instead of 0.22.

**The robot overshot its stops.** Goals were declared reached at 1.35 m/s, and the robot came to
rest 0.42 m away on average, once 0.12 m from a wall. With the footprint corrected, one such
overshoot left a shelf inside it and the collision monitor blocked all motion for good. The robot
now slows over the last metre (0.23 m average), and the monitor uses a 0.18 m circle, just outside
the 0.164 m body.

**`search` crashed or hung on exit** (the known exit code -6). Global ROS objects outlived DDS.
Reproduced 12 times out of 12 without Nav2, 0 out of 12 after releasing them before shutdown. A
hung `search` keeps its launch alive, and the old detector then feeds the next run as well.

## Limits

* The URDF caps rotation at 2.0 rad/s, so `max_rotational_vel: 2.5` has no effect beyond that.
* The wider margin makes a jam less likely; nothing detects one if it happens.
* The plan assumes the shipped map. Shelves or pallets moved in the world are not in it.
