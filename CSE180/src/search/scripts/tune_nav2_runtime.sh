#!/usr/bin/env bash
# Raise the Nav2 lifecycle bond timeout on an already-running stack.
#
# Why: the lifecycle managers use Nav2's 4 s default. During a full tour on this
# machine (Gazebo + 2 Hz ONNX inference on CPU), a CPU spike during a 6.28 rad
# spin left collision_monitor without a heartbeat for 4 s and the navigation
# lifecycle manager shut the whole Nav2 container down mid-tour (exit -6), which
# cascaded into 34 skipped waypoints and a rejected home goal.
#
# The parameter cannot be set from nav2_params_wh_tb4.yaml alone: nav2_bringup
# launches the managers with its own parameter set, so the section in our file is
# ignored (verified: /lifecycle_manager_navigation bond_timeout still read 4.0
# after adding it). Setting it on the live node does take effect.
#
# Run once after the simulation is up, before starting the search:
#   scripts/tune_nav2_runtime.sh
set -euo pipefail

for node in /lifecycle_manager_navigation /lifecycle_manager_localization; do
  ros2 param set "$node" bond_timeout 10.0
  ros2 param get "$node" bond_timeout
done
