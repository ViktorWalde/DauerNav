#!/usr/bin/env bash
#
# Starts interactive keyboard teleoperation publishing TwistStamped commands to /cmd_vel
# for the DauerNav Ackermann controller in ROS 2 Jazzy.
#
# Usage:
#   ./tools/teleop_m1.sh [linear_speed_mps] [angular_turn_rad_s]

set -euo pipefail

SPEED="${1:-2.0}"
TURN="${2:-0.45}"

exec ros2 run teleop_twist_keyboard teleop_twist_keyboard \
  --ros-args \
  -p stamped:=true \
  -p frame_id:=base_footprint \
  -p speed:="$SPEED" \
  -p turn:="$TURN" \
  -r cmd_vel:=/cmd_vel
