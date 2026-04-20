# 3D Stereo Scanning Plan (ZED 2i + RTAB-Map, No ZED SDK)

## Goals

- Build a ROS 2 repository/workspace for 3D scanning and SLAM using a **ZED 2i** in **pure stereo mode** (no ZED SDK).
- Use **RTAB-Map** for stereo visual odometry and mapping.
- Use **CUDA-accelerated stereo matching** (libSGM GPU) replacing CPU `stereo_image_proc`.
- Publish all camera/imu/slam topics under the namespace prefix: **`/rov/stereo/...`**.
- Acquire IMU data from ZED 2i directly over USB (without vendor SDK). Support **two IMU modes** (with/without) switchable at launch.
- **Export dense 3D reconstructions** (point cloud and mesh) with a **three.js web viewer** for inspection.
- Provide a **Foxglove Studio GUI** for live visualization (stereo images, disparity, point cloud) and export controls.

## Key constraints and assumptions

1. No ZED SDK usage at runtime.
2. Stereo video is consumed from Linux camera interfaces (V4L2/UVC). The ZED 2i exposes a **single side-by-side UVC frame** that must be split into left/right images in software.
3. IMU must be obtained from a raw USB interface (HID/libusb). **Note:** the ZED 2i's Bosch BMI088 IMU is accessed through a vendor-specific USB interface, not a standard HID/IIO class device. A feasibility spike is mandatory before committing to this path (see Phase 0). Fallback: external IMU (e.g., BNO085 over I2C/UART).
4. ROS 2 target baseline: **Ubuntu 24.04 + ROS 2 Jazzy**.
5. Target compute: x86 with **NVIDIA Quadro M1200** (compute capability 5.0, 4 GB VRAM). Also tested on NVIDIA Jetson if applicable.
6. The system operates on an **ROV** — bandwidth to topside, power budget, and underwater optical conditions must be addressed.
7. **NVIDIA Isaac ROS is NOT viable** — requires compute capability >= 7.2. We use libSGM + OpenCV CUDA instead.
8. **Gaussian Splatting: deferred** — current GPU cannot run GS training (needs compute >= 7.0 and >= 8 GB VRAM). Architecture allows future addition.

## High-level architecture

```
ZED 2i (UVC)                    USB/HID (or external IMU)
     |                                   |
[rov_stereo_camera]              [rov_stereo_imu_usb]  (conditional: imu_mode=on)
     |                                   |
 left/right raw                   imu/data_raw
     |                                   |
[rov_stereo_sgm_gpu]             [imu_filter_madgwick]
 GPU: CUDA rectify + SGM                |
     |                                imu/data
 rect images + disparity                |
 + disparity/colorized           -------+
     |                          /
[rtabmap_ros] <----------------
     |
 odom / cloud_map / mapData
     |
[rov_stereo_postproc]
 cloud filter / mesh export / web viewer / system status
     |
[foxglove_bridge] --websocket--> Foxglove Studio
                                  +------------------+------------------+-----------------+
                                  | Left Rectified   | Right Rectified  | Disparity       |
                                  | (Image panel)    | (Image panel)    | (Image panel)   |
                                  +------------------+------------------+-----------------+
                                  |              3D Panel — Live Point Cloud               |
                                  +-------------------------------------------------------+
                                  | Control Panel: [Export Cloud] [Export Mesh] [Viewer]   |
                                  | IMU: OFF | Status: Scanning | FPS: 28.5               |
                                  +-------------------------------------------------------+
```

### Node descriptions

- **`rov_stereo_camera`** node
  - Captures the side-by-side stereo frame via V4L2/OpenCV.
  - **Splits into left/right images** (always required for ZED 2i UVC).
  - Publishes `/rov/stereo/left/image_raw` and `/rov/stereo/right/image_raw` with synchronized headers.
  - Publishes calibrated camera info topics from stored YAML.
  - Configurable resolution and FPS via parameters (see target modes below).
  - Publishes diagnostics: FPS, dropped frames, exposure, gain.

- **`rov_stereo_sgm_gpu`** node (**CUDA-accelerated**, replaces `stereo_image_proc`)
  - Subscribes to raw left/right images + `CameraInfo` (synced via `message_filters`).
  - On first `CameraInfo`: computes rectification maps and uploads to GPU (`cv::cuda::remap`).
  - Each frame: GPU rectification -> GPU SGM disparity (libSGM) -> colorize disparity (JET) -> publish.
  - Publishes `/rov/stereo/left/image_rect`, `/rov/stereo/right/image_rect`, `/rov/stereo/disparity`, `/rov/stereo/disparity/colorized`.
  - Parameters: P1, P2, num_disparities, uniqueness_ratio, colormap.

- **`rov_stereo_imu_usb`** node (conditional on `imu_mode`)
  - Reads raw IMU packets from USB (vendor-specific interface).
  - Converts to SI units (m/s^2, rad/s) and publishes `/rov/stereo/imu/data_raw`.
  - **Fallback node** (`rov_stereo_imu_external`): driver for BNO085 or similar external IMU if native USB extraction proves infeasible.

- **`imu_filter_madgwick`** (standard ROS 2 package, conditional on `imu_mode`)
  - Fuses accel + gyro into orientation.
  - Publishes `/rov/stereo/imu/data`.

- **`rtabmap_ros`**
  - Consumes stereo + camera_info + optional IMU (depending on `imu_mode`).
  - Publishes odom/map/cloud topics under `/rov/stereo/rtabmap/...`.
  - Two config profiles: `rtabmap_imu_on.yaml` and `rtabmap_imu_off.yaml`.

- **`rov_stereo_postproc`** — multiple nodes:
  - **`cloud_filter_node`** (C++): Statistical outlier removal + voxel downsampling. Publishes filtered cloud.
  - **`mesh_export_node`** (Python): Poisson surface reconstruction via PCL/Open3D. Exposes `ExportMesh` and `ExportCloud` services.
  - **`disparity_colorizer_node`** (Python): Backup colorizer if `sgm_gpu_node` doesn't publish colorized directly. Subscribes to `stereo_msgs/DisparityImage`, publishes colorized `sensor_msgs/Image`.
  - **`web_viewer_node`** (Python): Serves a three.js web page on `localhost:8080` for mesh/cloud inspection. `OpenViewer` service triggers browser open.
  - **`system_status_node`** (Python): Aggregates status from all nodes, publishes `SystemStatus` at 1 Hz.

- **`rov_stereo_description`**
  - URDF and static TFs for camera and IMU frames.

- **`rov_stereo_foxglove`** (TypeScript, not a ROS 2 ament package)
  - Foxglove Studio custom extension with control panel buttons.
  - Builds to `.foxe` file loaded in Foxglove.

## Target stereo modes (ZED 2i UVC)

| Mode   | Side-by-side resolution | Per-eye   | Max FPS |
|--------|------------------------|-----------|---------|
| HD2K   | 4416 x 1242            | 2208x1242 | 15      |
| HD1080 | 3840 x 1080            | 1920x1080 | 30      |
| HD720  | 2560 x 720             | 1280x720  | 60      |
| VGA    | 1344 x 376             | 672x376   | 100     |

**Default target: HD720 @ 30 FPS** (good balance of resolution and real-time SLAM performance). Configurable via launch parameter.

At HD720, a single grayscale frame is ~0.9 MB. SGM working memory is ~18-36 MB — fits easily in 4 GB VRAM.

## Repository/workspace layout

```text
3dCam_ws/
  src/
    rov_stereo_interfaces/         # Custom msgs/srvs — build first
      package.xml
      CMakeLists.txt
      msg/
        SystemStatus.msg
      srv/
        ExportMesh.srv
        ExportCloud.srv
        OpenViewer.srv
        SetImuMode.srv
    rov_stereo_bringup/
      launch/
        stereo_camera.launch.py
        imu.launch.py
        sgm_gpu.launch.py
        slam_rtabmap.launch.py
        postproc.launch.py
        foxglove.launch.py
        full_stack.launch.py       # Top-level, accepts imu_mode arg
      config/
        rtabmap_base.yaml          # Shared RTAB-Map params
        rtabmap_imu_on.yaml        # IMU-enabled overlay
        rtabmap_imu_off.yaml       # IMU-disabled overlay
        stereo_camera_params.yaml
        imu_params.yaml
        sgm_gpu_params.yaml
        foxglove/
          default_layout.json      # Importable Foxglove layout
    rov_stereo_camera/
      src/
      include/
      config/
        calibration/               # Stereo calibration YAML files
      test/
    rov_stereo_sgm_gpu/            # CUDA rectification + SGM disparity
      src/
        sgm_gpu_node.cpp
      include/rov_stereo_sgm_gpu/
        sgm_gpu_node.hpp
      config/
        sgm_params.yaml
      launch/
        sgm_gpu.launch.py
    rov_stereo_imu_usb/
      src/
      include/
      config/
      test/
    rov_stereo_postproc/
      src/
        cloud_filter_node.cpp
      scripts/
        mesh_export_node.py
        disparity_colorizer_node.py
        web_viewer_node.py
        system_status_node.py
      www/                         # three.js web viewer assets
        index.html
        viewer.js
      config/
    rov_stereo_description/
      urdf/
      meshes/
    rov_stereo_foxglove/           # Foxglove custom extension (TypeScript)
      package.json
      tsconfig.json
      src/
        index.ts
        ControlPanel.tsx
      dist/                        # Built .foxe file
    rov_stereo_tools/
      scripts/
        record_bag.sh
        calibrate_stereo.py
        validate_tf.py
        export_cloud.py
    docker/
      Dockerfile.jazzy             # Multi-stage: OpenCV+CUDA, then workspace
      docker-compose.yaml          # NVIDIA runtime passthrough
```

## Required topic contract (`/rov/stereo/...`)

### Camera topics

| Topic | Type | QoS | Source |
|-------|------|-----|--------|
| `/rov/stereo/left/image_raw` | sensor_msgs/Image | Best-effort, depth 1 | rov_stereo_camera |
| `/rov/stereo/right/image_raw` | sensor_msgs/Image | Best-effort, depth 1 | rov_stereo_camera |
| `/rov/stereo/left/camera_info` | sensor_msgs/CameraInfo | Reliable, depth 1 | rov_stereo_camera |
| `/rov/stereo/right/camera_info` | sensor_msgs/CameraInfo | Reliable, depth 1 | rov_stereo_camera |
| `/rov/stereo/left/image_rect` | sensor_msgs/Image | Best-effort, depth 1 | rov_stereo_sgm_gpu |
| `/rov/stereo/right/image_rect` | sensor_msgs/Image | Best-effort, depth 1 | rov_stereo_sgm_gpu |
| `/rov/stereo/disparity` | stereo_msgs/DisparityImage | Best-effort, depth 1 | rov_stereo_sgm_gpu |
| `/rov/stereo/disparity/colorized` | sensor_msgs/Image | Best-effort, depth 1 | rov_stereo_sgm_gpu |

### Compressed transport (for topside streaming)

| Topic | Type | Notes |
|-------|------|-------|
| `/rov/stereo/left/image_raw/compressed` | sensor_msgs/CompressedImage | via image_transport |
| `/rov/stereo/right/image_raw/compressed` | sensor_msgs/CompressedImage | via image_transport |

### IMU topics (only when `imu_mode=on`)

| Topic | Type | QoS |
|-------|------|-----|
| `/rov/stereo/imu/data_raw` | sensor_msgs/Imu | Best-effort, depth 5 |
| `/rov/stereo/imu/data` | sensor_msgs/Imu | Best-effort, depth 5 |
| `/rov/stereo/imu/mag` | sensor_msgs/MagneticField | Best-effort, depth 5 |

### RTAB-Map topics

| Topic | Type |
|-------|------|
| `/rov/stereo/rtabmap/odom` | nav_msgs/Odometry |
| `/rov/stereo/rtabmap/mapData` | rtabmap_msgs/MapData |
| `/rov/stereo/rtabmap/cloud_map` | sensor_msgs/PointCloud2 |
| `/rov/stereo/rtabmap/grid_map` | nav_msgs/OccupancyGrid |
| `/rov/stereo/rtabmap/map_path` | nav_msgs/Path |

### System status topic

| Topic | Type | QoS |
|-------|------|-----|
| `/rov/stereo/status` | rov_stereo_interfaces/SystemStatus | Reliable, depth 1 |

### Post-processing services

| Service | Type | Description |
|---------|------|-------------|
| `/rov/stereo/postproc/export_cloud` | rov_stereo_interfaces/ExportCloud | Save filtered cloud to PLY/PCD |
| `/rov/stereo/postproc/export_mesh` | rov_stereo_interfaces/ExportMesh | Generate and save mesh to OBJ/PLY |
| `/rov/stereo/postproc/open_viewer` | rov_stereo_interfaces/OpenViewer | Open three.js web viewer (localhost:8080) |

## IMU mode switching

RTAB-Map reads `wait_imu_to_init` at startup and cannot hot-swap IMU fusion. **Launch-level switching** is the clean approach.

```bash
# Without IMU (default)
ros2 launch rov_stereo_bringup full_stack.launch.py imu_mode:=off

# With IMU
ros2 launch rov_stereo_bringup full_stack.launch.py imu_mode:=on
```

When `imu_mode=on`:

- `imu.launch.py` is included (starts IMU driver + Madgwick filter).
- `slam_rtabmap.launch.py` loads `rtabmap_imu_on.yaml` overlay (`wait_imu_to_init: true`, `Optimizer/GravitySigma: 0.1`).

When `imu_mode=off`:

- IMU nodes are NOT launched.
- `slam_rtabmap.launch.py` loads `rtabmap_imu_off.yaml` overlay (`wait_imu_to_init: false`, `Optimizer/GravitySigma: 0.0`).

The Foxglove control panel displays current IMU mode as a read-only indicator. Switching requires relaunch.

## Foxglove Studio visualization

**RViz2** is the primary GUI (launched by default via `full_stack.launch.py`). Foxglove Studio is optional — start it separately with `foxglove.launch.py` and connect via WebSocket (`ws://0.0.0.0:8765`).

### Layout (4 zones)

| Zone | Panel type | Topic |
|------|-----------|-------|
| Top-left | Image | `/rov/stereo/left/image_rect` |
| Top-center | Image | `/rov/stereo/right/image_rect` |
| Top-right | Image | `/rov/stereo/disparity/colorized` |
| Middle | 3D | `/rov/stereo/rtabmap/cloud_map` + TF + Path |
| Bottom | Custom extension | Control buttons + status display |

### Custom extension: `rov-stereo-control-panel`

Scaffolded with `create-foxglove-extension`. Buttons call ROS 2 services via `context.callService()`:

| Button | Service called | Effect |
|--------|---------------|--------|
| Export Cloud | `/rov/stereo/postproc/export_cloud` | Saves filtered PLY/PCD to disk |
| Export Mesh | `/rov/stereo/postproc/export_mesh` | Generates mesh, saves OBJ/PLY |
| Open Mesh Viewer | `/rov/stereo/postproc/open_viewer` | Opens three.js viewer in browser |

Status display subscribes to `/rov/stereo/status` and shows: FPS, map point count, IMU mode, scan state.

Layout file: `src/rov_stereo_bringup/config/foxglove/default_layout.json` (importable in Foxglove).

## Three.js web mesh viewer

The `web_viewer_node` serves a lightweight three.js-based page on `localhost:8080`:

- Loads exported mesh (OBJ/PLY) or point cloud via HTTP.
- three.js from CDN + OBJLoader/PLYLoader.
- Orbit controls, zoom, pan for inspection.
- Auto-opens default browser on service call (`webbrowser.open()`).
- Stays running until stopped or next export replaces the file.

## CUDA acceleration strategy

### Why not Isaac ROS

NVIDIA Isaac ROS `isaac_ros_stereo_image_proc` requires compute capability >= 7.2 (Volta+). The Quadro M1200 is compute 5.0 (Maxwell). **Not compatible.**

### Approach: libSGM + OpenCV CUDA

**Build from source (two dependencies):**

1. **OpenCV with CUDA** — needed for GPU rectification (`cv::cuda::remap`):

   ```bash
   cmake -DWITH_CUDA=ON \
         -DCUDA_ARCH_BIN=5.0 \
         -DBUILD_opencv_cudastereo=ON \
         -DBUILD_opencv_cudaimgproc=ON \
         -DBUILD_opencv_cudawarping=ON \
         -DCMAKE_INSTALL_PREFIX=/usr/local ..
   ```

2. **libSGM** (github.com/fixstars/libSGM) — CUDA Semi-Global Matching:

   ```bash
   cmake -DCMAKE_CUDA_ARCHITECTURES=50 -DBUILD_SHARED_LIBS=ON ..
   ```

### Pipeline

```
raw left/right → GPU cv::cuda::remap (rectify) → GPU libSGM (disparity) → colorize → publish
```

This replaces the CPU `stereo_image_proc` entirely. Expected benefit: 3-5x faster disparity computation at HD720.

### Optional: rebuild RTAB-Map with CUDA OpenCV

After OpenCV+CUDA is installed in `/usr/local`, rebuild `rtabmap` from source with `-DWITH_CUDA=ON -DOpenCV_DIR=/usr/local/lib/cmake/opencv4`. This enables GPU-accelerated feature detection (SURF/ORB/GFTT). Marginal gain on 4 GB Maxwell — profile before committing.

## TF/frame conventions

```
rov_base_link
  +-- rov_stereo_link           (camera body center)
       +-- rov_left_optical_frame   (z-forward, x-right, y-down)
       +-- rov_right_optical_frame
  +-- rov_imu_link              (aligned with IMU axes)
```

- All optical frames follow REP-103 (z-forward, x-right, y-down).
- Static transforms are defined in URDF and validated in RViz/Foxglove.
- Camera-to-IMU extrinsic must be calibrated (use `kalibr` or manual measurement).

## Step-by-step execution plan

### Phase 0 — Hardware interface feasibility (CRITICAL first milestone)

**This phase is a go/no-go gate. Do not proceed until all checks pass.**

1. Connect ZED 2i, enumerate with `v4l2-ctl --list-devices` and `lsusb -v`.
2. Verify side-by-side stereo frame capture at target resolution:

   ```bash
   v4l2-ctl -d /dev/videoX --list-formats-ext
   ffplay /dev/videoX   # visual check
   ```

3. **IMU USB investigation** (high risk):
   - Run `lsusb -v` to find ZED 2i USB interfaces (vendor 0x2b03).
   - Check for HID interface exposing IMU data.
   - Attempt to read raw HID reports with `hidraw` or `libusb`.
   - If IMU is not accessible: **activate fallback plan** (external IMU).
   - Document exact USB interface IDs, endpoints, and data format.
4. **CUDA verification**: run `nvidia-smi` and CUDA `deviceQuery` to confirm GPU is functional.
5. Benchmark raw capture latency and CPU usage at target resolution.

**Exit criteria:**

- Camera stream confirmed at HD720 side-by-side.
- IMU path confirmed OR fallback IMU selected and wired.
- CUDA toolkit functional on Quadro M1200.
- Document created: `docs/hardware_interface_report.md`.

### Phase 1 — Interface package and stereo capture

1. Create `rov_stereo_interfaces` package with all custom msgs/srvs. **Build first** — other packages depend on it.
2. Create `rov_stereo_camera` ROS 2 package (ament_cmake).
3. Implement camera node:
   - Open V4L2 device via OpenCV `VideoCapture`.
   - Split side-by-side frame into left/right at each capture.
   - Assign shared `stamp` to both image headers from `rclcpp::Clock`.
   - Publish on correct topics with correct QoS.
4. Load calibration from YAML and publish `CameraInfo` synchronized with images.
5. Add `image_transport` support for compressed transport.
6. Add diagnostics: FPS, dropped frames, left-right timestamp skew, exposure.
7. Write basic unit tests (frame splitting, CameraInfo loading).

**Exit criteria:** stable `/rov/stereo/left|right/image_raw` at 30 FPS, `ros2 topic hz` confirms rate.

### Phase 2 — Calibration and rectification

1. Print calibration target (ChArUco board recommended for robustness).
2. Capture calibration dataset (50+ stereo pairs at varying poses).
3. Compute intrinsics + stereo extrinsics using OpenCV's `stereoCalibrate`.
4. Store calibration YAML files in `rov_stereo_camera/config/calibration/`.
5. **Validate**: check epipolar alignment (horizontal scanline test on rectified pair).

**If operating underwater:** perform a second calibration through the ROV's viewport/dome port, as refraction changes the effective intrinsics.

**Exit criteria:** valid `camera_info`, mean reprojection error < 0.5 px.

### Phase 3 — CUDA stereo pipeline (`rov_stereo_sgm_gpu`)

1. Build OpenCV from source with CUDA (`-DCUDA_ARCH_BIN=5.0`).
2. Build libSGM from source (`-DCMAKE_CUDA_ARCHITECTURES=50`).
3. Create `rov_stereo_sgm_gpu` package.
4. Implement `sgm_gpu_node`:
   - Subscribe to raw stereo + CameraInfo.
   - GPU rectification via `cv::cuda::remap`.
   - GPU SGM disparity via libSGM.
   - Colorize disparity (JET colormap).
   - Publish rectified images + disparity + colorized disparity.
5. Benchmark: target >= 25 Hz disparity at HD720. Verify with `nvidia-smi` GPU utilization.

**Exit criteria:** GPU-accelerated disparity at target FPS, verified rectification quality.

### Phase 4 — USB IMU driver (or external IMU fallback)

**Path A: ZED 2i native IMU**

1. Implement low-level USB reader using `libusb` or `hidapi`.
2. Reverse-engineer packet format (accel XYZ, gyro XYZ, timestamp).
3. Parse with correct scaling (BMI088: accel +/-24g, gyro +/-2000 dps).
4. Publish `/rov/stereo/imu/data_raw` at >= 200 Hz.
5. Validate: gravity vector at rest should read ~9.81 m/s^2 on one axis.

**Path B: External IMU fallback (BNO085 or similar)**

1. Wire IMU to companion computer via I2C/UART.
2. Use existing ROS 2 driver or write thin wrapper.
3. Remap to `/rov/stereo/imu/data_raw`.

**Common steps (both paths):**
4. Add `imu_filter_madgwick` for orientation estimation.
5. Add bias estimation and zero-rate diagnostics.

**Exit criteria:** stable gravity axis at rest, < 1% packet loss, consistent sample rate.

### Phase 5 — Time synchronization and TF integrity

1. Define timestamp policy:
   - Camera: stamped at capture time using system monotonic clock.
   - IMU: stamped at arrival time with configurable offset correction.
   - Strategy: use `message_filters::ApproximateTimeSynchronizer` downstream.
2. Create URDF (`rov_stereo_description`) with full static TF chain.
3. Publish and verify static TF tree with `tf2_tools view_frames`.
4. Run `rtabmap_ros` TF diagnostic — zero TF extrapolation warnings.
5. **Camera-to-IMU extrinsic calibration** (if using IMU fusion):
   - Use `kalibr` IMU-camera calibration, or
   - Measure physical offset and rotation manually from CAD/datasheet.

**Exit criteria:** coherent synchronized data flow, no TF errors in 5-minute recording.

### Phase 6 — RTAB-Map integration with IMU modes

1. Configure `rtabmap_ros` for stereo odometry mode:
   - Input: GPU-rectified left/right + camera_info from `rov_stereo_sgm_gpu`.
   - Two config profiles for IMU on/off.
2. Create `rtabmap_base.yaml`, `rtabmap_imu_on.yaml`, `rtabmap_imu_off.yaml`.
3. Create `full_stack.launch.py` with `imu_mode` argument.
4. Remap all outputs to `/rov/stereo/rtabmap/...`.
5. Tune parameters for underwater/ROV conditions:
   - Feature detector: GFTT or ORB (robust to low texture).
   - Increase `Vis/MinInliers` for reliability.
   - Enable `RGBD/AngularUpdate` and `RGBD/LinearUpdate` thresholds.
   - Set memory management (`Mem/STMSize`, `Mem/IncrementalMemory`).
6. Test both IMU modes — verify RTAB-Map starts cleanly in each.
7. Verify loop closure detection on a return-to-start trajectory.

**Exit criteria:** continuous odometry and growing 3D map in both IMU modes, loop closures detected.

### Phase 7 — Post-processing, mesh export, and web viewer

1. Create `rov_stereo_postproc` package.
2. Implement `cloud_filter_node` (C++): statistical outlier removal + voxel downsampling.
3. Implement `mesh_export_node` (Python): Poisson surface reconstruction, `ExportMesh` + `ExportCloud` services.
4. Implement `web_viewer_node` (Python): three.js HTTP server on `localhost:8080`, `OpenViewer` service.
5. Implement `disparity_colorizer_node` (Python): backup colorizer for Foxglove.
6. Implement `system_status_node` (Python): aggregates and publishes `SystemStatus` at 1 Hz.
7. Add offline processing script for rosbag-based reconstruction.

**Exit criteria:** clean exportable 3D model, mesh viewable in browser.

### Phase 8 — Foxglove extension and GUI

1. Install Node.js, scaffold extension with `create-foxglove-extension`.
2. Implement `ControlPanel.tsx`:
   - "Export Cloud" button → calls `ExportCloud` service.
   - "Export Mesh" button → calls `ExportMesh` service.
   - "Open Mesh Viewer" button → calls `OpenViewer` service.
   - Status display subscribing to `/rov/stereo/status`.
   - IMU mode indicator (read-only).
3. Build `.foxe` file.
4. Create `default_layout.json` with all panels configured.
5. Create `foxglove.launch.py` that starts `foxglove_bridge`.
6. Document: how to install Foxglove, load extension, import layout.

**Exit criteria:** Foxglove shows all 4 zones with live data, buttons trigger services successfully.

### Phase 9 — Bringup, Docker, testing, and documentation

1. Finalize all launch files, verify `full_stack.launch.py` brings up everything.
2. Docker setup:
   - `Dockerfile.jazzy` with multi-stage OpenCV+CUDA build.
   - `docker-compose.yaml` with NVIDIA runtime.
3. Write integration tests:
   - Launch test: all nodes start without error.
   - TF test: expected frames exist and are connected.
   - Rosbag replay test: odometry output from recorded data.
4. Add README with:
   - Hardware setup and wiring.
   - Build and install instructions (including OpenCV+CUDA and libSGM from source).
   - Startup sequence and troubleshooting.
   - Calibration procedure.
   - Foxglove setup guide.
5. Add rosbag recording script for validation runs.

**Exit criteria:** single-command bringup for full pipeline, Docker build succeeds, documented.

## Validation matrix

| Test | What it validates | Pass criteria |
|------|-------------------|---------------|
| Bench static (60s) | IMU bias/noise, camera stability | IMU gravity vector < 0.1 m/s^2 drift, 0 dropped camera frames |
| CUDA disparity | GPU stereo pipeline | >= 25 Hz at HD720, `nvidia-smi` shows GPU utilization |
| Short trajectory (2 min) | Odometry smoothness | No odometry jumps > 5cm between frames |
| Loop closure (return to start) | Map consistency | Final position error < 5% of trajectory length |
| Low texture scene | VO robustness | Odometry maintained (may degrade, must not fail) |
| Long run (15 min) | Memory/CPU stability | No memory leak, CPU < 90%, no crashes |
| IMU mode toggle | Both launch profiles | RTAB-Map starts cleanly with `imu_mode:=on` and `imu_mode:=off` |
| Foxglove GUI | Full visualization | All panels display, all buttons work, status updates |
| Mesh export + viewer | Export pipeline | OBJ file written, three.js viewer opens in browser |
| Underwater (if applicable) | Full pipeline in target environment | Odometry tracks, cloud is geometrically plausible |

Each validation run should produce:

- Rosbag recording
- Parameter snapshot (`ros2 param dump`)
- Metrics log (FPS, CPU, GPU memory, dropped frames, map point count)

## Underwater / ROV-specific considerations

1. **Viewport refraction**: If the camera looks through a flat port or dome, intrinsics change underwater. Re-calibrate through the port, or model refraction explicitly.
2. **Artificial lighting**: Uneven lighting causes exposure variation. Use auto-exposure or fixed exposure with manual gain tuning.
3. **Color attenuation**: Red channel drops off rapidly underwater. Consider white-balancing or histogram equalization before feeding RTAB-Map.
4. **Turbidity/particles**: Backscatter from particles degrades stereo matching. Use short-baseline illumination geometry to minimize backscatter.
5. **Bandwidth to topside**: Raw stereo at HD720@30fps ~ 1.3 Gbps. Use compressed image transport or run SLAM onboard and stream only results + compressed video topside.
6. **Vibration from thrusters**: May affect IMU. Consider low-pass filtering or mounting isolation.

## Risks and mitigations

| # | Risk | Likelihood | Impact | Mitigation |
|---|------|-----------|--------|------------|
| 1 | IMU not accessible without SDK | **High** | High | Phase 0 feasibility spike. Fallback: external BNO085/ICM-42688 IMU. |
| 2 | Factory stereo calibration unavailable | Medium | Medium | Full custom stereo calibration in Phase 2. Commit calibration files. |
| 3 | Clock drift between camera and IMU | Medium | Medium | Central timestamp strategy + ApproximateTimeSynchronizer + diagnostics. |
| 4 | Feature-poor underwater scenes | Medium | High | ORB/GFTT features + IMU fusion + exposure tuning + consider adding structured light projector. |
| 5 | Refraction through viewport | Medium | High | In-water calibration or refraction model. |
| 6 | Bandwidth to topside insufficient | Low | Medium | Run SLAM onboard, stream compressed video + odom only. |
| 7 | GPU VRAM insufficient at higher resolutions | Medium | Medium | Default to HD720. Profile GPU memory with `nvidia-smi`. Reduce if needed. |
| 8 | V4L2 driver instability at high FPS | Low | Medium | Pin kernel/driver versions. Add watchdog and auto-restart in launch. |
| 9 | libSGM build fails on compute 5.0 | Low | High | Verify in Phase 0. Fallback: OpenCV CUDA `StereoBM`/`StereoSGBM` (slower). |

## Dependencies and prerequisites

### System packages

- `ros-jazzy-desktop` (or `ros-jazzy-ros-base` + individual packages)
- `ros-jazzy-rtabmap-ros`
- `ros-jazzy-stereo-image-proc` (used as fallback if CUDA build fails)
- `ros-jazzy-imu-filter-madgwick`
- `ros-jazzy-image-transport-plugins` (for compressed transport)
- `ros-jazzy-foxglove-bridge`
- `ros-jazzy-diagnostic-updater`
- `libopencv-dev` (>= 4.5, system version; CUDA version built from source)
- `libusb-1.0-0-dev` / `libhidapi-dev` (for IMU)
- `libpcl-dev` (for post-processing)
- CUDA toolkit (matching GPU compute 5.0)

### Built from source

- **OpenCV with CUDA** — installed to `/usr/local` (see CUDA acceleration section)
- **libSGM** — CUDA SGM library (github.com/fixstars/libSGM)
- **rtabmap** (optional) — rebuild with CUDA OpenCV for GPU feature detection

### Python packages (for tools/scripts)

- `opencv-python`
- `numpy`
- `open3d` (for mesh reconstruction)
- `trimesh` (lightweight mesh I/O alternative)

### Node.js (for Foxglove extension)

- Node.js >= 16
- `@foxglove/create-foxglove-extension`

## Concrete deliverables checklist

- [ ] Phase 0 hardware report (`docs/hardware_interface_report.md`)
- [ ] `rov_stereo_interfaces` package with all custom msgs/srvs
- [ ] ROS 2 packages scaffolded and buildable (`colcon build` passes)
- [ ] Stereo raw topics under `/rov/stereo/...`
- [ ] Stereo calibration files committed
- [ ] CUDA stereo pipeline (`rov_stereo_sgm_gpu`) producing rectified + disparity
- [ ] USB IMU node (or external fallback) publishing `/rov/stereo/imu/data_raw`
- [ ] TF tree validated in Foxglove/RViz
- [ ] RTAB-Map online odometry + map in both IMU modes
- [ ] Post-processing: filtered cloud + mesh export
- [ ] Three.js web mesh viewer on localhost:8080
- [ ] Foxglove extension with control panel + layout file
- [ ] Full bringup launch (`full_stack.launch.py imu_mode:=on|off`)
- [ ] Docker build setup
- [ ] Integration tests passing
- [ ] README runbook with calibration, Foxglove setup, and troubleshooting
- [ ] Validation rosbags and baseline metrics committed/referenced

## Recommended implementation order

| Phase | What | Duration | Depends on |
|-------|------|----------|------------|
| 0 | Hardware feasibility (camera + IMU + CUDA) | 1-2 days | — |
| 1 | `rov_stereo_interfaces` + `rov_stereo_camera` | 2-3 days | Phase 0 |
| 2 | Calibration + `rov_stereo_description` (URDF/TF) | 1-2 days | Phase 1 |
| 3 | Build OpenCV+CUDA + libSGM + `rov_stereo_sgm_gpu` | 3-5 days | Phase 2 |
| 4 | `rov_stereo_imu_usb` (or external fallback) | 2-4 days | Phase 0 |
| 5 | Time sync + TF integrity | 1 day | Phases 3, 4 |
| 6 | RTAB-Map integration + IMU mode configs | 2-3 days | Phase 5 |
| 7 | `rov_stereo_postproc` (cloud, mesh, web viewer, status) | 3-4 days | Phase 6 |
| 8 | Foxglove extension + layout | 3-4 days | Phase 7 |
| 9 | Docker, testing, documentation | 3-4 days | Phase 8 |

**Total estimated effort: 21-31 working days** (solo developer).

## Future enhancements (when better GPU is available)

- **Gaussian Splatting**: Export RTAB-Map keyframes + poses + point cloud in nerfstudio format. Train with `gsplat`/`nerfstudio` on a workstation with compute >= 7.0 and >= 8 GB VRAM. View with ROSplat (ROS 2 native GS visualizer).
- **Isaac ROS stereo**: Replace libSGM with `isaac_ros_stereo_image_proc` for even faster SGM (requires compute >= 7.2).
- **Real-time Gaussian SLAM**: MonoGS (CVPR 2024) or SplaTAM for real-time GS-based SLAM.
