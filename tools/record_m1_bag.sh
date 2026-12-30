#!/usr/bin/env bash
#
# Records a reproducible M1 DauerNav simulation session into MCAP format
# containing sensors, wheel odometry, ground truth, commands, and TF.
#
# Usage:
#   ./tools/record_m1_bag.sh [output_dir]

set -euo pipefail

OUTPUT_DIR="${1:-bags/m1_$(date -u +%Y%m%d_%H%M%S)}"
mkdir -p "$(dirname "$OUTPUT_DIR")"

printf 'Recording M1 topics into %s (storage: mcap)\n' "$OUTPUT_DIR"
exec ros2 bag record \
  --storage mcap \
  --use-sim-time \
  --output "$OUTPUT_DIR" \
  /clock \
  /cmd_vel \
  /ground_truth/odom \
  /imu/data \
  /joint_states \
  /scan \
  /tf \
  /tf_static \
  /wheel_odom
