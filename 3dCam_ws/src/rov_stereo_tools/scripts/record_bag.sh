#!/usr/bin/env bash
# Record a rosbag of the full ROV stereo topic set for offline replay / validation.
# Usage: record_bag.sh [output_name]  (default: rov_stereo_$(date +%Y%m%d_%H%M%S))
set -euo pipefail

NAME="${1:-rov_stereo_$(date +%Y%m%d_%H%M%S)}"
OUT_DIR="${ROV_BAG_DIR:-$HOME/rov_bags}"
mkdir -p "$OUT_DIR"

TOPICS=(
  /rov/stereo/left/image_raw
  /rov/stereo/right/image_raw
  /rov/stereo/left/camera_info
  /rov/stereo/right/camera_info
  /rov/stereo/left/image_rect
  /rov/stereo/right/image_rect
  /rov/stereo/disparity
  /rov/stereo/disparity/colorized
  /rov/stereo/imu/data_raw
  /rov/stereo/imu/data
  /rov/stereo/rtabmap/odom
  /rov/stereo/rtabmap/cloud_map
  /rov/stereo/rtabmap/mapData
  /rov/stereo/status
  /tf
  /tf_static
)

echo "Recording to $OUT_DIR/$NAME — Ctrl-C to stop."
exec ros2 bag record -o "$OUT_DIR/$NAME" "${TOPICS[@]}"
