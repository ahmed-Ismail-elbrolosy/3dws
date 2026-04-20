#!/usr/bin/env bash
# Capture RAW camera + IMU to a timestamped rosbag — replayable to reproduce the session.
# Only sensor sources are recorded; downstream (rect/disparity/odom/map) is regenerable.
#
# Usage:
#   capture_raw.sh [name]             # record until Ctrl-C
#   capture_raw.sh [name] <duration>  # record for N seconds then stop
#
# Env:
#   ROV_BAG_DIR  output root (default: ~/rov_bags)
#   STORAGE      rosbag storage id: mcap | sqlite3 (default: mcap)
set -euo pipefail

STAMP="$(date +%Y%m%d_%H%M%S)"
NAME="${1:-session_$STAMP}"
DURATION="${2:-}"
OUT_DIR="${ROV_BAG_DIR:-$HOME/rov_bags}"
STORAGE="${STORAGE:-mcap}"
BAG_PATH="$OUT_DIR/$NAME"

mkdir -p "$OUT_DIR"

# Raw sources only — everything downstream can be regenerated on replay
TOPICS=(
  # Camera raw
  /rov/stereo/left/image_raw
  /rov/stereo/right/image_raw
  /rov/stereo/left/camera_info
  /rov/stereo/right/camera_info
  # IMU raw
  /rov/stereo/imu/data_raw
  /rov/stereo/imu/mag
  # Static TF (URDF frames — needed for replay)
  /tf_static
)

DURATION_ARG=()
if [[ -n "$DURATION" ]]; then
  DURATION_ARG=(--max-duration "$DURATION")
fi

# Write a manifest alongside the bag so the capture is self-describing
MANIFEST="$BAG_PATH.manifest.yaml"
cat > "$MANIFEST" <<EOF
# ROV stereo raw capture manifest
capture:
  name: $NAME
  started_at: $(date --iso-8601=seconds)
  host: $(hostname)
  user: $USER
  storage: $STORAGE
  duration_arg: ${DURATION:-unbounded}
topics:
$(printf '  - %s\n' "${TOPICS[@]}")
replay:
  # To replay as if the camera/IMU were live:
  #   ros2 bag play $BAG_PATH --clock
  # Then launch the pipeline with use_sim_time:=true on all nodes.
EOF

echo "─────────────────────────────────────────────────"
echo "  Output   : $BAG_PATH"
echo "  Storage  : $STORAGE"
echo "  Manifest : $MANIFEST"
echo "  Duration : ${DURATION:-unbounded (Ctrl-C to stop)}"
echo "  Topics   :"
printf '    %s\n' "${TOPICS[@]}"
echo "─────────────────────────────────────────────────"

exec ros2 bag record \
  -s "$STORAGE" \
  -o "$BAG_PATH" \
  "${DURATION_ARG[@]}" \
  "${TOPICS[@]}"
