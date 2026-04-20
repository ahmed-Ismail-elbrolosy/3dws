#!/bin/bash
# Start ROV stereo system: camera + SGM + IMU + RTAB-Map + RViz
# Usage: ./start.sh [imu_mode] [device_path] [depth_enhance] [sgbm_depth_enable] [use_gstream_capture]
#   imu_mode:    zed_imu (default) | simulate | disabled
#   device_path: /dev/video0 (default)
#   depth_enhance: true (default) | false
#   sgbm_depth_enable: false (default) | true
#   use_gstream_capture: defaults to sgbm_depth_enable when omitted
# Example direct GStreamer SGBM path:
#   ./start.sh zed_imu /dev/video0 true true true

set -e

WS_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
IMU_MODE="${1:-zed_imu}"
DEVICE="${2:-/dev/video0}"
DEPTH_ENHANCE="${3:-true}"
SGBM_DEPTH_ENABLE="${4:-false}"
USE_GSTREAM_CAPTURE="${5:-$SGBM_DEPTH_ENABLE}"

if [[ ! -f "$WS_DIR/install/setup.bash" ]]; then
    echo "[ERROR] Workspace not built. Run: cd $WS_DIR && colcon build --symlink-install"
    exit 1
fi

source /opt/ros/jazzy/setup.bash
source "$WS_DIR/install/setup.bash"

echo "---"
echo "  imu_mode   : $IMU_MODE"
echo "  device     : $DEVICE"
echo "  RViz       : enabled"
echo "  SLAM       : enabled"
echo "  Depth Enh. : $DEPTH_ENHANCE"
echo "  SGBM Depth : $SGBM_DEPTH_ENABLE"
echo "  GStream In : $USE_GSTREAM_CAPTURE"
echo "---"

exec ros2 launch rov_stereo_bringup full_stack.launch.py \
    imu_mode:="$IMU_MODE" \
    device_path:="$DEVICE" \
    enable_rviz:=true \
    enable_slam:=true \
    depth_enhance:="$DEPTH_ENHANCE" \
    sgbm_depth_enable:="$SGBM_DEPTH_ENABLE" \
    use_gstream_capture:="$USE_GSTREAM_CAPTURE"
