#!/usr/bin/env bash
# Raise the simulated robot's own speed limit from 0.5 to 1.5 m/s.
#
# Why this is needed: the TurtleBot4 model in the course image carries a diff-drive
# plugin with <max_linear_velocity>0.5</max_linear_velocity> hardcoded in its URDF.
# That cap is applied by Gazebo after Nav2, so raising vx_max in
# nav2_params_wh_tb4.yaml (0.5 -> 1.5) has no effect on its own: measured with
# `ros2 topic pub /cmd_vel {linear: {x: 1.5}}`, odometry stayed at exactly 0.500 m/s.
#
# The URDF lives in an installed ROS package, not in this workspace, so this script
# patches it in place and keeps a .orig backup. Re-run it after recreating the
# container. The matching Nav2-side changes are in the repo:
#   MRTP/src/gazeboenvs/params/nav2_params_wh_tb4.yaml
#     FollowPath replaced by Regulated Pure Pursuit at desired_linear_vel 1.5, because MPPI
#     kept commanding ~0.51 m/s in the aisles even with vx_max raised
#     velocity_smoother max_velocity [0.5,0,2.0] -> [1.5,0,2.0]
#     collision_monitor FootprintApproach time_before_collision 1.2 -> 0.4 s
#     (the approach zone caps speed at clearance / that time, which held the robot
#      at ~0.5 m/s in the aisles on its own)
#
# Angular speed is deliberately NOT scaled: at 2 Hz detection, a 3x faster spin
# would give about 4 frames per revolution and start missing people.
#
# Usage: raise_sim_speed_limit.sh [linear_m_s]   (default 1.5)
set -euo pipefail

NEW="${1:-1.5}"
URDF="/opt/ros/jazzy/share/nav2_minimal_tb4_description/urdf/icreate/create3.urdf.xacro"

if [[ ! -f "$URDF" ]]; then
  echo "not found: $URDF" >&2
  exit 1
fi

current=$(grep -oP '(?<=<max_linear_velocity>)[0-9.]+' "$URDF" | head -1)
echo "current max_linear_velocity: ${current:-none}"

if [[ -z "${current:-}" ]]; then
  echo "no <max_linear_velocity> tag found; nothing to patch" >&2
  exit 1
fi

[[ -f "$URDF.orig" ]] || cp "$URDF" "$URDF.orig"
sed -i "s|<max_linear_velocity>[0-9.]*</max_linear_velocity>|<max_linear_velocity>${NEW}</max_linear_velocity>|" "$URDF"
echo "set to: $(grep -oP '(?<=<max_linear_velocity>)[0-9.]+' "$URDF" | head -1) (backup: $URDF.orig)"
echo "restart the simulation for it to take effect (the URDF is read when the robot spawns)"
