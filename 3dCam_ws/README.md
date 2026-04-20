# ROV 3D Stereo Scanning Workspace

ROS 2 Jazzy workspace for 3D scanning and SLAM with a **ZED 2i** stereo camera
(no ZED SDK) + **RTAB-Map** + CUDA-accelerated SGM disparity. Topics live under
`/rov/stereo/...`. **RViz2** is the primary GUI (Foxglove kept as optional).

Camera capture uses a **native GStreamer appsink** pipeline
(`v4l2src → YUY2 → videoconvert → BGR → appsink`) — the buffer is split
in-place into left/right halves and published via `image_transport`, bypassing
OpenCV's VideoCapture for lower latency.

See `PLAN.md` for the full design and `docs/hardware_interface_report.md` for
the Phase 0 hardware verification.

## System requirements

| Item | Minimum |
|------|---------|
| OS | Ubuntu 24.04 |
| ROS 2 | Jazzy |
| GPU | NVIDIA compute ≥ 5.0 (tested: Quadro M1200 / 4 GB) |
| CUDA | 12.x (tested: 12.5) |
| Camera | ZED 2i (USB 3.0) |

All `ros-jazzy-*` deps (rtabmap-ros, foxglove-bridge, stereo-image-proc,
imu-filter-madgwick, image-transport-plugins, camera_info_manager) must be
installed from apt.

GStreamer dev packages are required to build `rov_stereo_camera`:

```bash
sudo apt install libgstreamer1.0-dev libgstreamer-plugins-base1.0-dev \
                 gstreamer1.0-plugins-base gstreamer1.0-plugins-good
```

## First-time setup

### 1. OpenCV with CUDA (for GPU rectification)

Ubuntu 24.04's `libopencv-contrib-dev` ships without CUDA. Build from source:

```bash
cd ~/src
git clone -b 4.10.0 https://github.com/opencv/opencv.git
git clone -b 4.10.0 https://github.com/opencv/opencv_contrib.git
cmake -S opencv -B opencv/build \
    -DOPENCV_EXTRA_MODULES_PATH=$PWD/opencv_contrib/modules \
    -DWITH_CUDA=ON -DCUDA_ARCH_BIN=5.0 \
    -DBUILD_opencv_cudastereo=ON \
    -DBUILD_opencv_cudaimgproc=ON \
    -DBUILD_opencv_cudawarping=ON \
    -DCMAKE_INSTALL_PREFIX=/usr/local
cmake --build opencv/build -j$(nproc) && sudo cmake --install opencv/build
```

If you skip this, `rov_stereo_sgm_gpu` falls back to CPU `StereoSGBM`
automatically (slower but functional).

### 2. libSGM (CUDA SGM implementation)

```bash
git clone https://github.com/fixstars/libSGM.git
cmake -S libSGM -B libSGM/build \
    -DCMAKE_CUDA_ARCHITECTURES=50 -DBUILD_SHARED_LIBS=ON
cmake --build libSGM/build -j$(nproc) && sudo cmake --install libSGM/build
```

### 3. Build the workspace

```bash
cd ~/prjs/ROV/3dCam_ws
source /opt/ros/jazzy/setup.zsh
colcon build --symlink-install
source install/setup.zsh
```

Order of dependencies is respected by colcon — `rov_stereo_interfaces` builds
first.

### 4. Foxglove extension (optional)

```bash
cd src/rov_stereo_foxglove
npm install && npm run build
cp *.foxe ~/.foxglove-studio/extensions/
```

## Running

### Full stack (camera + SGM + IMU + RTAB-Map + postproc + RViz)

```bash
ros2 launch rov_stereo_bringup full_stack.launch.py
```

Default `imu_mode:=zed_imu`. To bench-test without hardware IMU:

```bash
ros2 launch rov_stereo_bringup full_stack.launch.py imu_mode:=simulate
ros2 launch rov_stereo_bringup full_stack.launch.py imu_mode:=disabled
```

Toggles:

```bash
ros2 launch rov_stereo_bringup full_stack.launch.py \
    enable_slam:=false enable_rviz:=false \
    device_path:=/dev/video2
```

Foxglove remains available as an optional standalone launch:

```bash
ros2 launch rov_stereo_bringup foxglove.launch.py
```

### Individual launch files

| File | Purpose |
|------|---------|
| `stereo_camera.launch.py` | GStreamer V4L2 capture + frame split |
| `sgm_gpu.launch.py` | CUDA rectify + SGM disparity |
| `imu.launch.py` | IMU driver + Madgwick filter |
| `slam_rtabmap.launch.py` | Stereo odometry + SLAM |
| `postproc.launch.py` | Cloud filter, mesh export, web viewer, status |
| `foxglove.launch.py` | (optional) foxglove_bridge WebSocket server |
| `rviz.launch.py` | standalone rviz2 with stereo_pipeline config |

## Calibration

Placeholder intrinsics ship in
`src/rov_stereo_camera/config/calibration/*_hd720.yaml` — replace before
running in production:

```bash
ros2 launch rov_stereo_bringup stereo_camera.launch.py &
ros2 run rov_stereo_tools calibrate_stereo.py \
    --pattern 9x6 --square 0.025 --pairs 40 \
    --out src/rov_stereo_camera/config/calibration/
```

Target reprojection error **< 0.5 px**. Underwater operation requires a
second calibration with the dome port installed (refraction changes the
effective intrinsics).

## Useful helpers

| Command | Effect |
|---------|--------|
| `ros2 run rov_stereo_tools record_bag.sh` | Record all `/rov/stereo/*` + TF into `~/rov_bags/` |
| `ros2 run rov_stereo_tools validate_tf.py` | Verify the TF tree is complete (returns 0 / 1) |
| `ros2 run rov_stereo_tools export_cloud.py --path /tmp/scan.ply` | Trigger mesh-export service |

## RViz usage

`full_stack.launch.py` starts `rviz2` by default with
`config/rviz/stereo_pipeline.rviz` loaded. Displays included:

- TF tree (all `rov_*` frames) and RobotModel
- `/rov/stereo/left/image_rect`, `/right/image_rect`
- `/rov/stereo/disparity/colorized`, `/rov/stereo/depth`
- `/rov/stereo/rtabmap/cloud_map` PointCloud2

Disable with `enable_rviz:=false` or launch standalone via
`rviz.launch.py`.

## Foxglove (optional)

Still available as a standalone launch (`foxglove.launch.py`). Connect to
`ws://<host>:8765`. Layout in
`src/rov_stereo_bringup/config/foxglove/default_layout.json`; the custom
`rov-stereo-control-panel` extension adds Export Cloud / Export Mesh /
Open Viewer buttons + live status display.

## Topic contract (abridged)

| Topic | Purpose |
|-------|---------|
| `/rov/stereo/{left,right}/image_raw` | raw per-eye YUYV-split image |
| `/rov/stereo/{left,right}/image_rect` | rectified image |
| `/rov/stereo/disparity` + `.../colorized` | SGM disparity |
| `/rov/stereo/imu/data_raw` / `.../data` | raw / filtered IMU |
| `/rov/stereo/rtabmap/{odom,cloud_map,mapData,grid_map,map_path}` | SLAM outputs |
| `/rov/stereo/status` | 1 Hz `SystemStatus` aggregation |

Services:

| Service | |
|---------|-|
| `/rov/stereo/postproc/export_cloud` | save filtered cloud (PLY/PCD) |
| `/rov/stereo/postproc/export_mesh`  | Poisson mesh to OBJ/PLY |
| `/rov/stereo/postproc/open_viewer`  | open three.js viewer on `localhost:8080` |

## Troubleshooting

- **`Cannot open device /dev/video0`** → another process (Cheese, Chrome)
  has the device. `fuser /dev/video0` and kill the holder.
- **`message_filters ApproximateTime sync not firing`** → left/right
  stamps drift. Increase `sync_queue_size` or reduce camera FPS.
- **RTAB-Map `wait_imu_to_init`** hangs → `imu_mode` is `zed_imu` but the
  USB driver isn't publishing. Switch to `simulate` or `disabled` and
  investigate `imu_usb_node` logs separately.
- **SGM disparity looks flat** → intrinsics are still the uncalibrated
  placeholders. Run `calibrate_stereo.py`.

## Project status

See `PLAN.md` phase list. Completed so far: Phase 0 (camera confirmed; IMU
pending), Phase 1, Phase 3, Phase 7 scaffolding, Phase 8 (Foxglove
extension built). Pending: real stereo calibration (Phase 2), IMU
hardware validation (Phase 4), RTAB-Map field tuning (Phase 6), Docker
(Phase 9).
