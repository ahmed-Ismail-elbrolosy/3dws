---
tags:
  - rov
  - ros2
  - guide
  - stereo-vision
  - slam
aliases:
  - onboarding
  - junior-guide
description: Complete onboarding guide for the ROV 3D stereo scanning workspace. Start here if you are new to the project.
---

# ROV Stereo Vision — Junior Developer Guide

> [!INFO] Start here
> This guide explains the **entire system** from hardware to RViz. Read it top-to-bottom once, then use it as a reference. You do not need prior ROS 2 experience — concepts are explained when first introduced.

> [!INFO] Recent architecture changes (Apr 2026)
> - Camera capture now uses a **native GStreamer appsink** pipeline (not `cv::VideoCapture`). Lower latency, zero-copy buffer split.
> - **RViz2** is now the primary GUI. Foxglove kept as optional (`foxglove.launch.py`).
>
> Related files: [[README]] · [[PLAN]] · [[docs/hardware_interface_report]]

---

## Contents

1. [[#The Big Picture]]
2. [[#Hardware]]
3. [[#Software Stack]]
4. [[#Workspace Layout]]
5. [[#Master Topic & Service Reference]]
6. [[#Node Reference]]
7. [[#Custom Messages & Services]]
8. [[#TF Frame Tree]]
9. [[#Launch System]]
10. [[#Configuration Files]]
11. [[#RViz Setup (primary GUI)]]
12. [[#How-To Workflows]]
13. [[#Debugging Guide]]
14. [[#Glossary]]

---

## The Big Picture

This workspace turns a **ZED 2i stereo camera** into a live 3D scanner for an ROV (remotely operated vehicle). The camera sees in stereo (two images at once, like your eyes), and the software computes depth from the difference between the two views, builds a 3D map of the environment, and lets you export that map as a mesh you can view in a browser.

> [!NOTE] Why no ZED SDK?
> Stereolabs makes an official SDK for the ZED 2i. We deliberately **do not use it**. The camera is accessed as a plain Linux V4L2 USB webcam (`/dev/video0`). This means:
> - No vendor licence or subscription needed
> - Works on any Linux machine
> - Code is portable and auditable
> - The trade-off: we have to implement stereo matching ourselves (that's the CUDA SGM node)

### Full Pipeline

```mermaid
flowchart LR
    HW["🎥 ZED 2i\n/dev/video0\nUSB 3.0"]

    subgraph ROS ["ROS 2 Nodes"]
        CAM["stereo_camera_node\nSplit L/R frames\nPublish CameraInfo"]
        SGM["sgm_gpu_node\nGPU rectify\nSGM disparity"]
        IMU["imu_usb_node\nIMU driver\n200 Hz"]
        MAD["imu_filter_madgwick\nOrientation fusion"]
        ODOM["stereo_odometry\nFrame-to-frame tracking"]
        SLAM["rtabmap\nLoop closure\n3D map"]
        FILT["cloud_filter_node\nVoxel + outlier removal"]
        MESH["mesh_export_node\nPoisson reconstruction"]
        WEB["web_viewer_node\nHTTP :8080"]
        STAT["system_status_node\n1 Hz status"]
        FOX["foxglove_bridge\nWebSocket :8765"]
    end

    subgraph OUT ["Outputs"]
        FS["Foxglove Studio\nbrowser GUI"]
        BRW["Browser\nlocalhost:8080\nThree.js viewer"]
        PLY["PLY / OBJ\nmesh files"]
    end

    HW -->|"YUYV side-by-side"| CAM
    HW -->|"USB HID\nIMU data"| IMU
    CAM -->|"left/right image_raw\ncamera_info"| SGM
    SGM -->|"image_rect\ndisparity\ndepth"| ODOM
    SGM -->|"image_rect"| SLAM
    IMU --> MAD
    MAD -->|"imu/data"| ODOM
    ODOM -->|"odom"| SLAM
    SLAM -->|"cloud_map"| FILT
    FILT -->|"cloud_filtered"| MESH
    MESH -->|"ExportCloud\nExportMesh"| PLY
    MESH -->|"OpenViewer"| WEB
    WEB --> BRW
    CAM & SGM & SLAM & STAT -->|"all topics"| FOX
    FOX --> FS
```

### Data flow in plain English

1. Camera publishes two raw images (left eye, right eye) 30 times per second.
2. The GPU node rectifies them (removes lens distortion, aligns rows) and computes a ==disparity map== — a grayscale image where brighter pixels are closer.
3. RTAB-Map uses the rectified stereo pair to track camera motion (==odometry==) and build a global ==point cloud== map.
4. Post-processing cleans the point cloud (removes noise, downsamples) and can export it as a 3D mesh file.
5. Everything is visible live in ==RViz2== (primary GUI). Foxglove is optional via `foxglove.launch.py`.

---

## Hardware

### ZED 2i Stereo Camera

The ZED 2i is a stereo camera that uses two lenses separated by 120 mm (the ==baseline==). It exposes itself to Linux as a **single USB webcam** that outputs both eyes side-by-side in one wide frame.

```
┌─────────────────────────────────────┐
│  Left eye (1280×720)  │  Right eye (1280×720)  │   ← What the OS sees: 2560×720
└─────────────────────────────────────┘
```

Our `stereo_camera_node` splits this into two separate images.

**USB identification:**
```bash
lsusb | grep -i stereolabs
# Bus 002 Device 005: ID 2b03:f880 STEREOLABS ZED 2i
```

**Supported modes (YUYV only):**

| Mode | Side-by-side res | Per-eye res | Max FPS | When to use |
|------|-----------------|-------------|---------|-------------|
| HD2K | 4416×1242 | 2208×1242 | 15 | Highest detail, slowest |
| HD1080 | 3840×1080 | 1920×1080 | 30 | High detail |
| **HD720** | **2560×720** | **1280×720** | **60** | **← We use this (default 30 FPS)** |
| VGA | 1344×376 | 672×376 | 100 | Fastest, lowest detail |

> [!TIP] Check what the camera offers on your machine
> ```bash
> v4l2-ctl -d /dev/video0 --list-formats-ext
> ```

### GPU — NVIDIA Quadro M1200

| Property | Value |
|----------|-------|
| CUDA compute capability | **5.0** (Maxwell) |
| VRAM | 4 GB |
| Driver | 535.288.01 |
| CUDA toolkit | 12.5 |

> [!WARNING] Compute capability 5.0 limits us
> NVIDIA Isaac ROS (Stereolabs' recommended ROS package) **requires compute ≥ 7.2**. The Quadro M1200 can't run it. This is why we built our own CUDA stereo pipeline using ==libSGM== instead.

---

## Software Stack

> [!NOTE] New to ROS 2? Read this first.
> **ROS 2** (Robot Operating System 2) is a middleware framework. Instead of one big program, you write many small independent programs called ==nodes==. Nodes communicate by:
> - **Publishing** data on named channels called ==topics== (one-to-many, fire-and-forget)
> - **Calling** remote functions called ==services== (request → response, like an API call)
> - **Broadcasting** coordinate frames via the ==TF== system (where is the camera relative to the robot?)
>
> Every node is a separate process. The `ros2` command-line tool lets you inspect them live.

| Software | Version | Role |
|----------|---------|------|
| Ubuntu | 24.04 | OS |
| ROS 2 Jazzy | — | Middleware & standard nodes |
| CUDA | 12.5 | GPU programming |
| OpenCV (CUDA build) | 4.10 | Image processing + GPU rectification |
| libSGM | source | CUDA Semi-Global Matching stereo |
| RTAB-Map | Jazzy apt | SLAM algorithm |
| Open3D | pip | Poisson mesh reconstruction |
| Foxglove Studio | latest | Visualization GUI |
| Node.js | — | Build the Foxglove extension |

> [!TIP] Full build instructions are in [[README]]

---

## Workspace Layout

```
3dCam_ws/
├── src/
│   ├── rov_stereo_interfaces/   ← Custom message & service types (BUILD FIRST)
│   ├── rov_stereo_camera/       ← V4L2 capture node
│   ├── rov_stereo_sgm_gpu/      ← CUDA stereo disparity node
│   ├── rov_stereo_imu_usb/      ← IMU USB driver node
│   ├── rov_stereo_postproc/     ← Cloud filter, mesh export, web viewer, status
│   ├── rov_stereo_foxglove/     ← Foxglove Studio custom extension (TypeScript)
│   ├── rov_stereo_bringup/      ← Launch files + YAML configs
│   ├── rov_stereo_description/  ← URDF robot model (defines TF frames)
│   ├── rov_stereo_tools/        ← Helper scripts (calibration, bag recording...)
│   └── third_party/
│       └── zed-open-capture/    ← Vendored ZED IMU USB library
├── build/                       ← colcon build output (git-ignored)
├── install/                     ← Installed files (source setup.zsh from here)
├── log/                         ← Build & run logs
├── docs/
│   └── hardware_interface_report.md
├── README.md
├── PLAN.md
└── GUIDE.md                     ← You are here
```

> [!NOTE] Build order matters
> `rov_stereo_interfaces` **must build before everything else** because all other packages import its message and service types. `colcon` handles this automatically via `package.xml` dependencies, but if you build a single package manually, build interfaces first.

```bash
# Build everything in the right order:
colcon build --symlink-install

# Source the install so ROS 2 can find your packages:
source install/setup.zsh
```

---

## Master Topic & Service Reference

Use this as a lookup table when debugging or extending the system.

### Topics

| Topic | Message Type | QoS | Published by | Consumed by |
|-------|-------------|-----|-------------|------------|
| `/rov/stereo/left/image_raw` | `sensor_msgs/Image` | Best-effort | stereo_camera | sgm_gpu |
| `/rov/stereo/right/image_raw` | `sensor_msgs/Image` | Best-effort | stereo_camera | sgm_gpu |
| `/rov/stereo/left/camera_info` | `sensor_msgs/CameraInfo` | Best-effort | stereo_camera | sgm_gpu |
| `/rov/stereo/right/camera_info` | `sensor_msgs/CameraInfo` | Best-effort | stereo_camera | sgm_gpu |
| `/rov/stereo/left/image_rect` | `sensor_msgs/Image` | Best-effort | sgm_gpu | rtabmap, foxglove |
| `/rov/stereo/right/image_rect` | `sensor_msgs/Image` | Best-effort | sgm_gpu | rtabmap, foxglove |
| `/rov/stereo/left/camera_info_rect` | `sensor_msgs/CameraInfo` | Best-effort | sgm_gpu | rtabmap |
| `/rov/stereo/right/camera_info_rect` | `sensor_msgs/CameraInfo` | Best-effort | sgm_gpu | rtabmap |
| `/rov/stereo/disparity` | `stereo_msgs/DisparityImage` | Best-effort | sgm_gpu | foxglove |
| `/rov/stereo/disparity/colorized` | `sensor_msgs/Image` | Best-effort | sgm_gpu | foxglove |
| `/rov/stereo/depth` | `sensor_msgs/Image` | Best-effort | sgm_gpu | — |
| `/rov/stereo/imu/data_raw` | `sensor_msgs/Imu` | Best-effort | imu_usb | imu_filter |
| `/rov/stereo/imu/mag` | `sensor_msgs/MagneticField` | Best-effort | imu_usb | — |
| `/rov/stereo/imu/data` | `sensor_msgs/Imu` | Best-effort | imu_filter | stereo_odometry, rtabmap |
| `/rov/stereo/rtabmap/odom` | `nav_msgs/Odometry` | Best-effort | stereo_odometry | rtabmap, system_status |
| `/rov/stereo/rtabmap/cloud_map` | `sensor_msgs/PointCloud2` | Reliable | rtabmap | cloud_filter, system_status |
| `/rov/stereo/rtabmap/grid_map` | `nav_msgs/OccupancyGrid` | — | rtabmap | foxglove |
| `/rov/stereo/rtabmap/mapData` | `rtabmap_msgs/MapData` | — | rtabmap | foxglove |
| `/rov/stereo/rtabmap/map_path` | `nav_msgs/Path` | — | rtabmap | foxglove |
| `/rov/stereo/cloud_filtered` | `sensor_msgs/PointCloud2` | Best-effort | cloud_filter | mesh_export |
| `/rov/stereo/status` | `rov_stereo_interfaces/SystemStatus` | Reliable | system_status | foxglove panel |

> [!TIP] Inspect live topics
> ```bash
> ros2 topic list                          # all active topics
> ros2 topic hz /rov/stereo/left/image_raw # check FPS
> ros2 topic echo /rov/stereo/status       # read status messages
> ros2 topic info /rov/stereo/disparity    # publishers + subscribers
> ```

### Services

| Service | Type | Server node |
|---------|------|------------|
| `/rov/stereo/postproc/export_cloud` | `rov_stereo_interfaces/ExportCloud` | mesh_export_node |
| `/rov/stereo/postproc/export_mesh` | `rov_stereo_interfaces/ExportMesh` | mesh_export_node |
| `/rov/stereo/postproc/open_viewer` | `rov_stereo_interfaces/OpenViewer` | web_viewer_node |

> [!TIP] Call a service from the terminal
> ```bash
> ros2 service call /rov/stereo/postproc/export_cloud \
>     rov_stereo_interfaces/srv/ExportCloud \
>     "{output_path: '/tmp/scan.ply', format: 'ply'}"
> ```

---

## Node Reference

### 1. `stereo_camera_node`

**Package:** `rov_stereo_camera` · **Source:** `src/rov_stereo_camera/src/stereo_camera_node.cpp`

Opens `/dev/video0` via a native **GStreamer appsink** pipeline (`v4l2src → YUY2 → videoconvert → BGR → appsink`), reads 2560×720 frames from the ZED 2i, horizontally splits each frame into a 1280×720 left image and a 1280×720 right image in the `new-sample` callback, and publishes them with synchronized timestamps. Also loads and publishes camera calibration (`CameraInfo`).

> [!NOTE] Why GStreamer instead of `cv::VideoCapture`?
> `cv::VideoCapture` added frame-copy latency and a polling timer. GStreamer's appsink delivers buffers push-style, uses mmap DMA, and lets us drop late frames cleanly (`drop=true max-buffers=2`). The result: lower and more stable latency from photon to ROS topic.
>
> Override the pipeline with the `pipeline_override` parameter for experiments (e.g. `nvv4l2camerasrc` on Jetson).

> [!NOTE]- Parameters
> | Parameter | Default | Effect |
> |-----------|---------|--------|
> | `device_path` | `/dev/video0` | Which camera device to open |
> | `frame_width` | `2560` | Side-by-side input width |
> | `frame_height` | `720` | Input height |
> | `fps` | `30` | Target capture framerate (GStreamer `framerate=fps/1`) |
> | `pipeline_override` | `""` | Optional full GStreamer pipeline string; empty = built-in v4l2src+videoconvert pipeline |
> | `frame_id_left` | `rov_left_optical_frame` | TF frame stamped on left images |
> | `frame_id_right` | `rov_right_optical_frame` | TF frame stamped on right images |
> | `camera_info_url_left` | `""` | Path to left calibration YAML. Empty = use `~/.ros/camera_info/left.yaml` |
> | `camera_info_url_right` | `""` | Path to right calibration YAML |

**Publishes:** `/rov/stereo/left/image_raw`, `/rov/stereo/right/image_raw`, `/rov/stereo/left/camera_info`, `/rov/stereo/right/camera_info`

**Subscribes:** nothing

> [!DANGER] Hard crash on missing device
> If `/dev/video0` is not accessible, the node throws `std::runtime_error("Camera open failed")` and crashes immediately. It does **not** retry. Fix: ensure no other process holds the device.
> ```bash
> fuser /dev/video0    # find what's holding it
> ```

> [!WARNING] Calibration fallback
> If `camera_info_url_*` parameters are empty, `camera_info_manager` looks for `~/.ros/camera_info/{left,right}.yaml`. If those don't exist either, it publishes identity matrices — the camera appears to have no distortion or focal length, and SLAM will not work.

---

### 2. `sgm_gpu_node`

**Package:** `rov_stereo_sgm_gpu` · **Source:** `src/rov_stereo_sgm_gpu/src/sgm_gpu_node.cpp`

Subscribes to raw stereo images and camera info. On the first valid `CameraInfo`, computes ==rectification== maps (removes lens distortion and aligns horizontal scanlines between left and right). Every 200 ms it runs ==Semi-Global Matching (SGM)== on the GPU to produce a dense ==disparity map==. Also computes pixel depth (Z = f × baseline / disparity) and colorizes the disparity with a JET colormap for visualization.

> [!NOTE] What is rectification?
> Raw camera images are distorted by the lens and the cameras aren't perfectly parallel. Rectification warps the images so that:
> 1. All lens distortion is removed
> 2. Any point in the left image has its match on the **same horizontal row** in the right image
>
> This is required for stereo matching algorithms to work correctly.

> [!NOTE] What is disparity?
> For any pixel in the left image, its corresponding pixel in the right image is shifted left by `d` pixels (because the right camera sees nearer objects as shifted more). That shift `d` is the ==disparity==. Larger disparity = closer to the camera. The formula for depth: **Z = (focal_length × baseline) / disparity**.

> [!NOTE]- Parameters
> | Parameter | Default | Effect |
> |-----------|---------|--------|
> | `num_disparities` | `128` | Max disparity range searched. Higher = sees closer objects. Must be divisible by 16. |
> | `block_size` | `5` | Matching window size. Larger = smoother but loses edge detail. |
> | `p1` | `10` | Penalty for 1-pixel disparity change (smoothness). |
> | `p2` | `120` | Penalty for larger disparity changes. Higher = smoother disparity. |
> | `min_disparity` | `0` | Minimum disparity offset. |
> | `uniqueness_ratio` | `5` | How much better the best match must be vs second-best (%). |

**Publishes:** `/rov/stereo/left/image_rect`, `/rov/stereo/right/image_rect`, `/rov/stereo/left/camera_info_rect`, `/rov/stereo/right/camera_info_rect`, `/rov/stereo/disparity`, `/rov/stereo/disparity/colorized`, `/rov/stereo/depth`

**Subscribes:** `/rov/stereo/left/image_raw`, `/rov/stereo/right/image_raw`, `/rov/stereo/left/camera_info`, `/rov/stereo/right/camera_info`

> [!WARNING] Will silently stall without calibration
> If `CameraInfo` arrives with an identity K matrix (uncalibrated), rectification maps are invalid. The node may publish garbage rectified images or hang waiting for a valid frame.

> [!WARNING] Processing rate is fixed at 5 Hz
> The node runs a 200 ms timer to trigger processing. It will ==skip frames== if left/right images don't share the same timestamp. Real capture rate (30 Hz) is faster than the SGM output rate (≤ 5 Hz). RTAB-Map only needs a few Hz to work.

> [!TIP] GPU vs CPU fallback
> The CMakeLists checks for `OpenCV CUDA stereo modules`. If built against a CUDA-enabled OpenCV, GPU SGM runs. Otherwise it falls back to CPU `StereoSGBM` automatically (same interface, much slower — expect 0.5–2 Hz at HD720).

---

### 3. `imu_usb_node`

**Package:** `rov_stereo_imu_usb` · **Source:** `src/rov_stereo_imu_usb/src/imu_usb_node.cpp`

Reads raw IMU data (accelerometer + gyroscope) and magnetometer from the ZED 2i over its USB HID interface using the `zed-open-capture` library (vendored in `third_party/`). Converts native units to SI and publishes at 200 Hz.

Unit conversions performed:
- Gyroscope: °/s → rad/s (multiply by π/180)
- Magnetometer: µT → Tesla (multiply by 1×10⁻⁶)
- Accelerometer: already in m/s²

> [!NOTE] Simulate mode
> If `simulate:=true`, the node **does not open any USB device**. Instead it publishes a constant gravity vector `(0, 0, 9.81 m/s²)` on the accelerometer axis. Use this to test the IMU processing pipeline (Madgwick filter, RTAB-Map IMU fusion) without needing the hardware IMU to be accessible.

> [!NOTE]- Parameters
> | Parameter | Default | Effect |
> |-----------|---------|--------|
> | `frame_id` | `rov_imu_link` | TF frame ID stamped on IMU messages |
> | `publish_rate` | `200.0` | IMU publication frequency in Hz |
> | `simulate` | `false` | If true, publish synthetic gravity instead of hardware |

**Publishes:** `/rov/stereo/imu/data_raw`, `/rov/stereo/imu/mag`

**Subscribes:** nothing

> [!DANGER] Fatal if no ZED found
> If `simulate:=false` and no ZED 2i is plugged in, the node fatals immediately. The `imu_mode:=zed_imu` launch option starts this in real mode.

---

### 4. `imu_filter_madgwick_node`

**Package:** `imu_filter_madgwick` (external ROS 2 apt package — not our code)

Takes raw accelerometer + gyroscope data and estimates the orientation of the sensor (which way is "up", what angle is the camera tilted at). Uses the ==Madgwick filter== algorithm, which is a computationally cheap alternative to an Extended Kalman Filter.

**Remapped subscriptions:** `/rov/stereo/imu/data_raw` (mapped from `imu/data_raw`)
**Remapped publications:** `/rov/stereo/imu/data` (mapped from `imu/data`)

> [!NOTE]- Key parameters (from `imu_params.yaml`)
> | Parameter | Value | Effect |
> |-----------|-------|--------|
> | `use_mag` | `false` | Don't use magnetometer for heading (unreliable underwater) |
> | `publish_tf` | `false` | Don't publish a TF transform (we don't need it) |
> | `world_frame` | `enu` | East-North-Up coordinate convention |
> | `gain` | `0.1` | Filter responsiveness (0 = slow/stable, 1 = fast/noisy) |

---

### 5. `stereo_odometry`

**Package:** `rtabmap_odom` (external ROS 2 apt package — not our code)

Computes ==visual odometry== from stereo images: tracks visual features (corners, edges) between frames and estimates how the camera moved. Outputs a running position+orientation estimate (`Odometry` message) and a TF transform from `odom` → `rov_base_link`.

> [!NOTE] What is odometry?
> Odometry is the estimate of where the robot has moved. Like a car's trip meter — it integrates small movements over time. It drifts over long distances (accumulated error) which is why RTAB-Map adds loop closures to correct it.

**Subscriptions (via remappings):** `/rov/stereo/left/image_rect`, `/rov/stereo/right/image_rect`, `/rov/stereo/left/camera_info_rect`, `/rov/stereo/right/camera_info_rect`, `/rov/stereo/imu/data` (if IMU enabled)

**Publishes:** `/rov/stereo/rtabmap/odom`, `/tf` (`odom → rov_base_link`)

> [!NOTE]- Key parameters (from `rtabmap_base.yaml`)
> | Parameter | Value | Effect |
> |-----------|-------|--------|
> | `Vis/FeatureType` | `8` (ORB) | Feature detector algorithm. ORB needs no extra library. |
> | `Vis/MaxFeatures` | `1000` | Max features tracked per frame. More = slower but more robust. |
> | `Vis/MinInliers` | `15` | Min feature matches needed to accept a pose estimate. |
> | `qos_image` | `2` (best-effort) | Must match the QoS of the image publisher. |

> [!WARNING] Fails in low-texture scenes
> ORB features rely on visual texture (corners, edges). Flat surfaces (sand, uniform walls) have few features → odometry fails or drifts. Consider switching to GFTT or increasing `Vis/MaxFeatures` in `rtabmap_base.yaml`.

---

### 6. `rtabmap`

**Package:** `rtabmap_slam` (external ROS 2 apt package — not our code)

The SLAM backend. Builds a database of ==keyframes== (selected camera poses with their associated images). When the camera revisits a place it's been before (==loop closure==), it corrects accumulated odometry drift by optimizing the full pose graph. Outputs a global 3D point cloud (`cloud_map`) and 2D occupancy grid.

> [!NOTE]- Key parameters (from `rtabmap_base.yaml`)
> | Parameter | Value | Effect |
> |-----------|-------|--------|
> | `Mem/IncrementalMemory` | `true` | Online SLAM (add keyframes as we go). |
> | `Mem/STMSize` | `30` | Short-term memory: how many recent keyframes to keep active. |
> | `Mem/RehearsalSimilarity` | `0.6` | Similarity threshold to merge near-identical frames. |
> | `Optimizer/Strategy` | `2` (GTSAM) | Pose graph optimizer. GTSAM is accurate but heavier than g2o. |
> | `Optimizer/Iterations` | `20` | Optimization passes per loop closure. |
> | `RGBD/AngularUpdate` | `0.1` rad | Only add keyframe if rotated ≥ 0.1 rad since last one. |
> | `RGBD/LinearUpdate` | `0.1` m | Only add keyframe if moved ≥ 0.1 m since last one. |

**Subscriptions:** Same as `stereo_odometry` + `/rov/stereo/rtabmap/odom`

**Publishes:** `/rov/stereo/rtabmap/cloud_map`, `/rov/stereo/rtabmap/grid_map`, `/rov/stereo/rtabmap/mapData`, `/rov/stereo/rtabmap/map_path`, `/tf` (`map → odom` correction)

> [!WARNING] `--delete_db_on_start`
> The launch file passes this flag, which **deletes the RTAB-Map database on every launch**. This means the map is never saved between runs. Remove this flag from `slam_rtabmap.launch.py` if you want persistent maps.

> [!WARNING] IMU mode affects startup
> With `rtabmap_imu_on.yaml` loaded (`imu_mode:=zed_imu` or `simulate`), RTAB-Map sets `wait_imu_to_init: true` — it will not start processing stereo images until it receives the first IMU message. If the IMU node isn't running, RTAB-Map hangs silently.

---

### 7. `cloud_filter_node`

**Package:** `rov_stereo_postproc` · **Source:** `src/rov_stereo_postproc/src/cloud_filter_node.cpp`

Subscribes to RTAB-Map's raw `cloud_map` and applies two PCL filters:
1. **Voxel grid downsampling** — divides 3D space into a grid of small cubes and replaces all points in each cube with one representative point. Reduces point count dramatically.
2. **Statistical Outlier Removal (SOR)** — for each point, computes the average distance to its K nearest neighbours. Points whose distance is more than N standard deviations above the mean are removed as noise.

> [!NOTE]- Parameters
> | Parameter | Default | Effect |
> |-----------|---------|--------|
> | `voxel_size` | `0.01` m | Cube side length (1 cm). Smaller = more points retained but slower. |
> | `sor_mean_k` | `50` | Neighbours to consider for outlier check. |
> | `sor_stddev_thresh` | `1.0` | How aggressively to remove outliers. Lower = more aggressive. |

**Subscribes:** `/rov/stereo/rtabmap/cloud_map`
**Publishes:** `/rov/stereo/cloud_filtered`

---

### 8. `mesh_export_node`

**Package:** `rov_stereo_postproc` · **Source:** `src/rov_stereo_postproc/scripts/mesh_export_node.py`

Listens to the filtered point cloud and provides two services:

- **`ExportCloud`** — dumps the point cloud to a PLY file. Each point has X, Y, Z, R, G, B fields.
- **`ExportMesh`** — runs Open3D's ==Poisson surface reconstruction== on the cloud to generate a closed triangular mesh, then saves it to PLY, OBJ, or STL. Removes low-density vertices (the 5th percentile by density) to clean up ragged edges.

**Default output directory:** `~/rov_exports/`

**Subscribes:** `/rov/stereo/cloud_filtered`
**Services:** `/rov/stereo/postproc/export_cloud`, `/rov/stereo/postproc/export_mesh`

> [!WARNING] `open3d` must be installed
> ```bash
> pip install open3d
> ```
> The node fails at import time if `open3d` is missing. `ExportMesh` will not work.

> [!NOTE] Poisson reconstruction explained
> Poisson reconstruction fits a watertight surface to the point cloud. It works best when points have consistent normals (surface orientation). Sparse or noisy clouds produce ragged, artifact-filled meshes. Always run `ExportCloud` to check point cloud quality before attempting `ExportMesh`.

---

### 9. `web_viewer_node`

**Package:** `rov_stereo_postproc` · **Source:** `src/rov_stereo_postproc/scripts/web_viewer_node.py`

Runs a simple Python HTTP server on `localhost:8080` serving `src/rov_stereo_postproc/www/index.html`. When the `OpenViewer` service is called with a mesh file path, it serves that file and opens your default browser.

The viewer (`index.html`) uses **Three.js 0.168.0** (loaded from CDN) to render PLY or OBJ files with:
- Orbit controls (mouse: left=rotate, right=pan, scroll=zoom)
- Grid and axes helpers
- Automatic camera centering on the loaded model
- Dark theme

> [!NOTE]- Parameters
> | Parameter | Default | Effect |
> |-----------|---------|--------|
> | `port` | `8080` | HTTP server port |
> | `host` | `0.0.0.0` | Bind address |

**Services:** `/rov/stereo/postproc/open_viewer`

> [!WARNING] Requires a display
> `webbrowser.open()` needs a running display server (X11/Wayland). Over SSH without X-forwarding, the browser won't open. You can still manually navigate to `http://localhost:8080?file=yourfile.ply`.

---

### 10. `system_status_node`

**Package:** `rov_stereo_postproc` · **Source:** `src/rov_stereo_postproc/scripts/system_status_node.py`

Aggregates system health information from multiple topics and publishes a `SystemStatus` message at 1 Hz. This feeds the Foxglove Studio control panel status display.

**Subscribes:** `/rov/stereo/rtabmap/cloud_map`, `/rov/stereo/rtabmap/odom`
**Publishes:** `/rov/stereo/status`

> [!BUG] `imu_active` always reports `False`
> The code checks `self.imu_mode == 'enabled'` but the valid values passed from the launch are `'zed_imu'`, `'simulate'`, and `'disabled'`. The string `'enabled'` never matches, so the Foxglove panel always shows IMU as inactive even when the IMU is running.
> **Fix:** Change line `msg.imu_active = self.imu_mode == 'enabled'` to `msg.imu_active = self.imu_mode in ('zed_imu', 'simulate')`

> [!BUG] State never resets to `'idle'`
> Once odometry data is received, `state` is set to `'scanning'` and never goes back to `'idle'`, even if SLAM crashes. A timeout check (e.g., no odom message in 3 seconds → `'idle'`) would fix this.

---

## Custom Messages & Services

These are defined in the `rov_stereo_interfaces` package and **must be built first** before any other package.

### `SystemStatus.msg`

```
std_msgs/Header header       # timestamp
string state                 # "idle" or "scanning"
float32 fps                  # measured odometry rate
int32 map_point_count        # number of 3D points in the map
bool imu_active              # ⚠ currently broken — always False
string imu_mode              # "zed_imu" | "simulate" | "disabled"
string last_export_path      # path of last exported file (not yet populated)
```

### `ExportCloud.srv`

```
# Request
string output_path     # where to save (empty = auto timestamp in ~/rov_exports/)
string format          # "ply" (only PLY currently implemented)
---
# Response
bool success
string message
string file_path       # absolute path to the saved file
```

### `ExportMesh.srv`

```
# Request
string output_path     # where to save
string format          # "ply" | "obj" | "stl"
float32 voxel_size     # pre-mesh downsampling (0.0 = auto)
---
# Response
bool success
string message
string file_path
int32 num_vertices
int32 num_faces
```

### `OpenViewer.srv`

```
# Request
string file_path       # absolute path to the PLY/OBJ file to open
---
# Response
bool success
string message         # URL that was opened
```

### `SetImuMode.srv`

```
# Request
string mode            # "on" | "off"
---
# Response
bool success
string message
```

> [!NOTE] `SetImuMode` is currently unused
> It's defined but no node implements this service. IMU mode is set at launch time and cannot be changed at runtime (RTAB-Map reads `wait_imu_to_init` at startup only).

---

## TF Frame Tree

==TF== (Transform Library) tracks where every coordinate frame is relative to every other frame. Think of it as a live tree of 3D coordinate systems that nodes publish and other nodes query.

```mermaid
flowchart TD
    BASE["rov_base_link\n(Robot body origin)"]
    STEREO["rov_stereo_link\n(Camera rig center)\n+50mm X from base"]
    LEFT["rov_left_optical_frame\n(Left camera optical center)\n−60mm Y from stereo"]
    RIGHT["rov_right_optical_frame\n(Right camera optical center)\n+60mm Y from stereo"]
    IMU["rov_imu_link\n(IMU sensor location)\n+50mm X from base"]
    ODOM["odom\n(Odometry origin —\npublished by stereo_odometry)"]
    MAP["map\n(SLAM global frame —\npublished by rtabmap)"]

    MAP -->|"map → odom\ncorrection"| ODOM
    ODOM -->|"odom → rov_base_link\ntracked pose"| BASE
    BASE --> STEREO
    STEREO --> LEFT
    STEREO --> RIGHT
    BASE --> IMU
```

**Optical frame convention (REP-103):**
- **Z** points forward (out of the lens)
- **X** points right
- **Y** points down

This is standard for all ROS 2 camera frames. Don't confuse it with the robot body convention (X forward, Y left, Z up).

> [!TIP] Visualise the live TF tree
> ```bash
> ros2 run tf2_tools view_frames   # saves frames.pdf
> ros2 run rov_stereo_tools validate_tf.py  # checks all expected frames exist
> ```

---

## Launch System

### Startup sequence

```mermaid
sequenceDiagram
    participant L as full_stack.launch.py
    participant RSP as robot_state_publisher
    participant CAM as stereo_camera_node
    participant SGM as sgm_gpu_node
    participant IMU as imu_usb_node
    participant MAD as imu_filter_madgwick
    participant ODOM as stereo_odometry
    participant SLAM as rtabmap
    participant POST as postproc nodes (×4)
    participant FOX as foxglove_bridge

    L->>RSP: start (publishes URDF → /tf_static)
    L->>CAM: start
    L->>SGM: start
    L->>IMU: start (if imu_mode ≠ disabled)
    L->>MAD: start (if imu_mode ≠ disabled)
    L->>ODOM: start (if enable_slam=true)
    L->>SLAM: start (if enable_slam=true)
    L->>POST: start
    L->>FOX: start (if enable_foxglove=true)

    CAM-->>SGM: /image_raw topics
    SGM-->>ODOM: /image_rect + camera_info_rect
    IMU-->>MAD: /imu/data_raw
    MAD-->>ODOM: /imu/data
    ODOM-->>SLAM: /odom
    SLAM-->>POST: /cloud_map
```

### All launch files

| File | What it starts | Key arguments |
|------|---------------|---------------|
| `full_stack.launch.py` | Everything | `imu_mode`, `device_path`, `enable_slam`, `enable_rviz` |
| `stereo_camera.launch.py` | Camera node only | `params_file`, `device_path` |
| `sgm_gpu.launch.py` | SGM disparity node only | `params_file` |
| `imu.launch.py` | IMU driver + Madgwick | `imu_mode`, `params_file` |
| `slam_rtabmap.launch.py` | stereo_odometry + rtabmap | `imu_mode` |
| `postproc.launch.py` | cloud_filter + mesh_export + web_viewer + system_status | `imu_mode` |
| `foxglove.launch.py` | foxglove_bridge only | `port`, `address` |

### `full_stack.launch.py` arguments

| Argument | Values | Default | Effect |
|----------|--------|---------|--------|
| `imu_mode` | `zed_imu` / `simulate` / `disabled` | `zed_imu` | Controls IMU nodes and RTAB-Map IMU config |
| `device_path` | e.g. `/dev/video0` | `/dev/video0` | Camera device |
| `enable_slam` | `true` / `false` | `true` | Whether to start RTAB-Map |
| `enable_rviz` | `true` / `false` | `true` | Whether to start rviz2 with the stereo pipeline config |

**Example commands:**

```bash
# Full stack with real ZED IMU (default):
ros2 launch rov_stereo_bringup full_stack.launch.py

# No IMU hardware — synthetic gravity (bench test):
ros2 launch rov_stereo_bringup full_stack.launch.py imu_mode:=simulate

# Camera + SGM only — no SLAM, no RViz:
ros2 launch rov_stereo_bringup full_stack.launch.py \
    enable_slam:=false enable_rviz:=false imu_mode:=disabled

# Non-default camera device:
ros2 launch rov_stereo_bringup full_stack.launch.py device_path:=/dev/video2
```

> [!WARNING] `imu_mode:=zed_imu` blocks RTAB-Map startup
> When `imu_mode` is `zed_imu` or `simulate`, the RTAB-Map config has `wait_imu_to_init: true`. RTAB-Map will not process any stereo images until it receives the first IMU message. If `imu_usb_node` fails to start, everything downstream is silently blocked.
> **Quick diagnosis:** `ros2 topic hz /rov/stereo/imu/data_raw` — should see 200 Hz.

---

## Configuration Files

All configs live in `src/rov_stereo_bringup/config/` and are installed to `install/rov_stereo_bringup/share/rov_stereo_bringup/config/`.

### `stereo_camera_params.yaml`

```yaml
stereo_camera:
  ros__parameters:
    device_path: /dev/video0
    frame_width: 2560        # HD720 side-by-side
    frame_height: 720
    fps: 30.0
    camera_info_url_left: ""   # empty = use ~/.ros/camera_info/left.yaml
    camera_info_url_right: ""
```

To use the in-package placeholder calibration instead:
```yaml
camera_info_url_left: package://rov_stereo_camera/config/calibration/left_hd720.yaml
```

### `sgm_gpu_params.yaml`

```yaml
sgm_gpu:
  ros__parameters:
    num_disparities: 128   # search range 0–128 pixels
    block_size: 5          # matching window: 5×5
    p1: 10                 # small smoothness penalty
    p2: 120                # large smoothness penalty
    uniqueness_ratio: 10   # uniqueness check strictness
    speckle_window_size: 100
    speckle_range: 2
    colormap: jet
```

> [!TIP] Tuning SGM
> - **Far objects not detected?** Increase `num_disparities` (try 256).
> - **Noisy disparity?** Increase `p2` (try 200) or `block_size` (try 9).
> - **Too slow?** Decrease `num_disparities` (try 64) or increase `block_size`.

### `imu_params.yaml`

```yaml
imu_usb:
  ros__parameters:
    simulate: false        # set true for bench testing
    publish_rate: 200.0    # Hz

imu_filter:
  ros__parameters:
    use_mag: false         # magnetometer unreliable underwater
    publish_tf: false
    world_frame: enu
    gain: 0.1              # Madgwick filter convergence rate
```

### `rtabmap_base.yaml`

Shared parameters for both `stereo_odometry` and `rtabmap`. Uses the `/**:` wildcard to match any node name.

```yaml
/**:
  ros__parameters:
    subscribe_stereo: true       # stereo input mode
    Vis/FeatureType: "8"         # ORB features
    Vis/MaxFeatures: "1000"
    Vis/MinInliers: "15"
    RGBD/AngularUpdate: "0.1"    # add keyframe if rotated > 0.1 rad
    RGBD/LinearUpdate: "0.1"     # add keyframe if moved > 0.1 m
    Mem/STMSize: "30"            # keep 30 keyframes in short-term memory
    Optimizer/Strategy: "2"      # GTSAM
```

### `rtabmap_imu_on.yaml` / `rtabmap_imu_off.yaml`

Overlay files loaded on top of the base. `slam_rtabmap.launch.py` selects the correct one based on `imu_mode`.

```yaml
# imu_on overlay:
wait_imu_to_init: true
Optimizer/GravitySigma: "0.1"   # trust gravity direction from IMU

# imu_off overlay:
wait_imu_to_init: false
Optimizer/GravitySigma: "0.0"   # disable gravity constraint
```

---

## RViz Setup (primary GUI)

==RViz2== is the default visualization GUI. `full_stack.launch.py` starts `rviz2` automatically when `enable_rviz:=true` (default), loading `config/rviz/stereo_pipeline.rviz`.

### Launch

```bash
ros2 launch rov_stereo_bringup full_stack.launch.py
# or standalone (expects topics already running):
ros2 launch rov_stereo_bringup rviz.launch.py
```

### Display panels

| Display | Topic / source | Purpose |
|---------|----------------|---------|
| TF | (all TF broadcasters) | Full `rov_*` frame tree |
| RobotModel | `/robot_description` | URDF visualization of the ROV |
| Image (L) | `/rov/stereo/left/image_rect` | Rectified left camera |
| Image (R) | `/rov/stereo/right/image_rect` | Rectified right camera |
| Image (disparity) | `/rov/stereo/disparity/colorized` | JET-colored disparity |
| Image (depth) | `/rov/stereo/depth` | Depth map |
| PointCloud2 | `/rov/stereo/rtabmap/cloud_map` | Live SLAM point cloud |

### Toggling

```bash
# Disable RViz (headless):
ros2 launch rov_stereo_bringup full_stack.launch.py enable_rviz:=false
```

> [!TIP] Save your layout
> Edit `src/rov_stereo_bringup/config/rviz/stereo_pipeline.rviz` (or File → Save Config As in RViz) to persist panel changes across launches.

---

## Foxglove Studio (optional)

Foxglove is kept as an optional GUI for remote/browser-based viewing. It is **no longer launched by `full_stack.launch.py`** — start it separately when needed.

### Start the bridge

```bash
ros2 launch rov_stereo_bringup foxglove.launch.py
```

### Connect

1. Install Foxglove Studio (`snap install foxglove-studio` or `.deb` from https://foxglove.dev/download).
2. Open connection → **Rosbridge (WebSocket)** → `ws://<host>:8765`.
3. Import layout from `src/rov_stereo_bringup/config/foxglove/default_layout.json`.

### Custom extension: `rov-stereo-control-panel`

Installed from `src/rov_stereo_foxglove/rovstereo.rov-stereo-control-panel-0.1.0.foxe`.

| Button | Service | Effect |
|--------|---------|--------|
| Export Cloud (PLY) | `ExportCloud` | Saves filtered cloud to `~/rov_exports/*.ply` |
| Export Mesh (PLY) | `ExportMesh` | Poisson mesh reconstruction |
| Open Mesh Viewer | `OpenViewer` | Serves mesh, opens browser at `:8080` |

> [!WARNING] "Open Web Viewer" hardcodes `localhost:8080` — navigate to `http://<rov-ip>:8080` manually if Foxglove runs on a different host.

```bash
cp src/rov_stereo_foxglove/*.foxe ~/.foxglove-studio/extensions/
```

---

## How-To Workflows

### Boot up the full stack

- [ ] Connect ZED 2i via USB 3.0 (blue port)
- [ ] Verify camera: `lsusb | grep -i stereolabs` — should show `2b03:f880`
- [ ] Source ROS 2 and workspace:
  ```bash
  source /opt/ros/jazzy/setup.zsh
  source ~/prjs/ROV/3dCam_ws/install/setup.zsh
  ```
- [ ] Launch:
  ```bash
  ros2 launch rov_stereo_bringup full_stack.launch.py
  ```
- [ ] RViz opens automatically (set `enable_rviz:=false` for headless runs)

---

### Run camera only (no SLAM)

Useful when testing capture, calibration, or SGM without loading the full SLAM pipeline.

- [ ] `ros2 launch rov_stereo_bringup stereo_camera.launch.py`
- [ ] In another terminal: `ros2 topic hz /rov/stereo/left/image_raw` → should show ~30 Hz
- [ ] Optionally start SGM too: `ros2 launch rov_stereo_bringup sgm_gpu.launch.py`

---

### Run stereo calibration

Required before accurate 3D reconstruction. Uses a physical checkerboard (or ChArUco) target.

- [ ] Print a 9×6 checkerboard with 25 mm squares
- [ ] Start the camera: `ros2 launch rov_stereo_bringup stereo_camera.launch.py`
- [ ] In another terminal, run the calibration helper:
  ```bash
  ros2 run rov_stereo_tools calibrate_stereo.py \
      --pattern 9x6 --square 0.025 --pairs 40 \
      --out src/rov_stereo_camera/config/calibration/
  ```
- [ ] A preview window opens — hold the board at different angles, distances, and positions
- [ ] Press **SPACE** to capture a pair when the green corners are detected in both views
- [ ] After 40 pairs, press **ESC** — the tool runs `stereoCalibrate` and writes the YAML files
- [ ] Check the reported RMS error — should be **< 0.5 px** for good calibration
- [ ] Rebuild to install new files: `colcon build --packages-select rov_stereo_camera --symlink-install`

> [!WARNING] Underwater calibration
> Refraction through the ROV's dome port changes the effective focal length. For accurate underwater 3D, re-run calibration with the dome port installed and the camera pointed into water.

---

### Export a 3D mesh

- [ ] Start the full stack and scan the scene (move the ROV around to build the map)
- [ ] In RViz, confirm the `PointCloud2` display shows a growing `/rov/stereo/rtabmap/cloud_map`
- [ ] Trigger mesh export from the CLI:
  ```bash
  ros2 run rov_stereo_tools export_cloud.py --path /tmp/scan.ply
  # or call the mesh service:
  ros2 service call /rov/stereo/postproc/export_mesh \
      rov_stereo_interfaces/srv/ExportMesh "{output_path: '/tmp/scan_mesh.ply', format: 'ply'}"
  ```
- [ ] Wait (Poisson reconstruction can take 10–60 seconds for large clouds)
- [ ] Open the mesh viewer:
  ```bash
  ros2 service call /rov/stereo/postproc/open_viewer rov_stereo_interfaces/srv/OpenViewer "{}"
  # then visit http://localhost:8080
  ```
- [ ] Exported file is in `~/rov_exports/` with a timestamp name
- [ ] _Optional:_ launch `foxglove.launch.py` to use the control-panel buttons instead

---

### Record a rosbag

Rosbags let you replay recorded data offline — useful for testing or replaying a dive session.

- [ ] Start the full stack first
- [ ] In another terminal:
  ```bash
  ros2 run rov_stereo_tools record_bag.sh my_dive_session
  ```
- [ ] Press **Ctrl-C** to stop
- [ ] Bag is saved to `~/rov_bags/my_dive_session/`
- [ ] Replay: `ros2 bag play ~/rov_bags/my_dive_session/ --clock`

---

### Validate the TF tree

Run this after a fresh build or URDF change to confirm all frames are reachable.

```bash
# Start robot_state_publisher first:
ros2 launch rov_stereo_bringup full_stack.launch.py enable_slam:=false &

# Then validate:
ros2 run rov_stereo_tools validate_tf.py
# Exit code 0 = all frames OK, 1 = missing frame
```

---

## Debugging Guide

### Camera problems

> [!DANGER] Camera node crashes at startup — `Camera open failed`
> Another process is using `/dev/video0`.
> ```bash
> fuser /dev/video0          # which PID holds it
> kill <PID>                 # release it
> # Common culprits: Cheese, browser webcam access, a previous crashed node
> ```

> [!WARNING] Camera opens but wrong resolution negotiated
> V4L2 may fall back to a lower resolution. Check the node log for `Camera opened: Xx Y @ Z FPS`. If Z doesn't match your `fps` parameter, the camera doesn't support that combination. Refer to the modes table in [[#Hardware]].

### SGM / disparity problems

> [!WARNING] Disparity map is all black / all white
> - All black: no matches found. Check calibration — identity K matrix means rectification failed.
> - All white (saturated): `num_disparities` too small for the scene depth range. Increase to 256.
> - Mostly noise: increase `p2` (smoothness), check stereo sync timestamps.

> [!WARNING] `sgm_gpu_node` not publishing anything
> - Check it received a valid `CameraInfo`: `ros2 topic echo /rov/stereo/left/camera_info`
> - Check it received matching left/right frames: `ros2 topic hz /rov/stereo/left/image_raw /rov/stereo/right/image_raw` — both must match.
> - Look for timestamp mismatch warnings in the node log.

### SLAM problems

> [!WARNING] RTAB-Map not building a map — no `cloud_map` output
> 1. `imu_mode:=zed_imu` and `imu_usb_node` is not publishing? → RTAB-Map is blocked waiting for IMU. Fix: `imu_mode:=simulate` or `imu_mode:=disabled`.
> 2. Calibration is uncalibrated identity? → stereo odometry can't track features. Fix: run calibration.
> 3. Scene too dark / featureless? → ORB features fail. Add lighting or switch feature type.
> 4. Check odometry: `ros2 topic hz /rov/stereo/rtabmap/odom` — must be publishing.

> [!WARNING] Map drifts / no loop closures
> - Increase `Vis/MaxFeatures` in `rtabmap_base.yaml` (try 2000)
> - Decrease `Vis/MinInliers` carefully (lower threshold, more permissive but more false matches)
> - Move camera slowly (fast motion = motion blur = failed feature matching)

### IMU problems

> [!WARNING] `imu_usb_node` fails to start — `No ZED device found`
> USB permissions issue or device not found.
> ```bash
> lsusb | grep 2b03     # confirm ZED is visible
> ls -la /dev/bus/usb/002/   # check permissions
> # If needed, add udev rule:
> echo 'SUBSYSTEM=="usb", ATTR{idVendor}=="2b03", MODE="0666"' \
>     | sudo tee /etc/udev/rules.d/99-zed.rules
> sudo udevadm control --reload && sudo udevadm trigger
> ```

> [!BUG] IMU shows as inactive in Foxglove even when running
> Known bug in `system_status_node.py`. The `imu_active` field always reads `False`. See [[#10 system_status_node]] for the fix.

### Common diagnostic commands

| Command | What to check |
|---------|--------------|
| `ros2 node list` | Which nodes are running |
| `ros2 topic list` | Which topics are active |
| `ros2 topic hz /rov/stereo/left/image_raw` | Camera publishing rate |
| `ros2 topic hz /rov/stereo/imu/data_raw` | IMU publishing rate (expect ~200 Hz) |
| `ros2 topic hz /rov/stereo/rtabmap/odom` | Odometry rate |
| `ros2 topic echo --once /rov/stereo/status` | Full system status snapshot |
| `ros2 service list` | Which services are advertised |
| `ros2 run tf2_tools view_frames` | Generate TF tree PDF |
| `nvidia-smi` | GPU memory and utilisation |

---

## Glossary

| Term | Plain-English meaning |
|------|-----------------------|
| **ROS 2** | Robot Operating System 2 — middleware that lets independent programs (nodes) communicate with each other on a robot |
| **Node** | A single ROS 2 process. Each node does one job (e.g. "capture camera", "compute disparity") |
| **Topic** | A named data stream. Nodes publish to topics, other nodes subscribe. Like a radio channel. |
| **Service** | A remote function call. One node calls it, the server node executes and returns a result. Like an API endpoint. |
| **QoS** | Quality of Service — how reliably are messages delivered? `best-effort` = UDP-like (fast, may drop). `reliable` = TCP-like (guaranteed, slower). |
| **TF** | Transform — the system that tracks the 3D position of every named frame (camera, IMU, robot body) relative to every other frame |
| **URDF** | Unified Robot Description Format — XML file describing a robot's shape and joints |
| **xacro** | A macro language for URDF files (like XML + variables + includes) |
| **ament_cmake** | ROS 2's CMake-based build system helper |
| **colcon** | The build tool for ROS 2 workspaces (like `catkin_make` for ROS 1) |
| **Stereo camera** | Two cameras separated by a fixed distance (the ==baseline==). The difference between the two images encodes depth. |
| **Baseline** | The horizontal distance between the two camera lenses. ZED 2i: 120 mm. |
| **Disparity** | How many pixels a feature shifts between the left and right images. Large shift = close object. |
| **Rectification** | Warping stereo images so corresponding points lie on the same horizontal scanline. Required for stereo matching. |
| **SGM** | Semi-Global Matching — the disparity algorithm we use. Considers 8 directions of scan paths for smoothness. |
| **Odometry** | A running estimate of how far and in what direction the camera has moved. Accumulates error over time. |
| **SLAM** | Simultaneous Localisation and Mapping — building a map while simultaneously tracking your position in it |
| **Loop closure** | When SLAM recognises a place it's been before and corrects accumulated odometry drift |
| **Keyframe** | A selected camera pose (position + image) stored in the SLAM database. Not every frame is a keyframe. |
| **Point cloud** | A collection of 3D points (X, Y, Z), optionally with colour (R, G, B). The raw output of depth reconstruction. |
| **Voxel grid** | A 3D grid of fixed-size cubes (voxels). Used to downsample point clouds by replacing all points in a cube with one. |
| **SOR** | Statistical Outlier Removal — a filter that removes points far from their neighbours (noise). |
| **Poisson reconstruction** | An algorithm that fits a watertight triangular mesh surface to a point cloud. |
| **V4L2** | Video4Linux2 — the Linux kernel API for accessing webcams and capture cards |
| **UVC** | USB Video Class — a standard protocol for USB webcams. ZED 2i implements UVC. |
| **HID** | Human Interface Device — USB standard also used for some sensor interfaces (mice, joysticks, IMUs). |
| **Madgwick filter** | An efficient sensor-fusion algorithm that estimates orientation from accelerometer + gyroscope data |
| **GTSAM** | Georgia Tech Smoothing and Mapping — a factor graph optimisation library used by RTAB-Map |
| **Foxglove** | A web-based robot visualisation tool. Think RViz but in the browser. |
| **WebSocket** | A full-duplex network protocol. `foxglove_bridge` speaks WebSocket so Foxglove can read ROS 2 topics. |
| **ORB** | Oriented FAST and Rotated BRIEF — a fast, patent-free visual feature detector used by RTAB-Map |
| **colmap** | (Not used here) — an alternative offline 3D reconstruction tool |
| **REP-103** | ROS Enhancement Proposal 103 — the standard coordinate conventions for robot frames |
