#!/usr/bin/env bash
set -euo pipefail

RUN_NAME="${1:-hamr_vicon_straight_$(date +%Y%m%d_%H%M%S)}"
BAG_DIR="${2:-src/hamr_holonomic_robot/rosbags/${RUN_NAME}}"
STORAGE_ID="${STORAGE_ID:-mcap}"

TOPIC_REGEX='^/(HAMR_base|HAMR_turret)/(odom|pose|individual_marker_array)$|^/(reference_trajectory|waypoints_path|state_error|live_gains)$|^/(left_wheel|right_wheel|turret)/cmd_vel$'

mkdir -p "$(dirname "${BAG_DIR}")"

echo "Recording HAMR Vicon straight-run bag:"
echo "  output:  ${BAG_DIR}"
echo "  storage: ${STORAGE_ID}"
echo "  regex:   ${TOPIC_REGEX}"
echo
echo "Stop this recorder with Ctrl-C after the 2 m run finishes."

ros2 bag record \
  --storage "${STORAGE_ID}" \
  --output "${BAG_DIR}" \
  --regex "${TOPIC_REGEX}"
