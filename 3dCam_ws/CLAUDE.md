# ROV 3D Stereo Scanning Workspace

## Project
ROS 2 Jazzy workspace for 3D scanning with ZED 2i stereo camera + RTAB-Map SLAM. No ZED SDK — pure V4L2/UVC + CUDA stereo matching.

## System
- Ubuntu 24.04, ROS 2 Jazzy
- GPU: Quadro M1200 (compute 5.0, 4GB VRAM)
- All `ros-jazzy-*` packages (rtabmap-ros, foxglove-bridge, stereo-image-proc, imu-filter-madgwick, image-transport-plugins) are pre-installed as binaries

## Key decisions
- CUDA stereo via libSGM + OpenCV CUDA (NOT Isaac ROS — compute 5.0 too old)
- Foxglove Studio is the sole GUI (no custom Qt/RViz app)
- Mesh viewer: three.js web page on localhost:8080
- IMU: two modes (on/off) via launch argument, not runtime switching
- Gaussian Splatting: deferred until better GPU available
- All topics under `/rov/stereo/...` namespace

## Workspace structure
See PLAN.md for full layout. Key packages:
- `rov_stereo_interfaces` — custom msgs/srvs (build first)
- `rov_stereo_camera` — V4L2 capture + frame split
- `rov_stereo_sgm_gpu` — CUDA rectification + SGM disparity
- `rov_stereo_imu_usb` — IMU driver
- `rov_stereo_postproc` — cloud filter, mesh export, web viewer, status
- `rov_stereo_foxglove` — Foxglove custom extension (TypeScript)
- `rov_stereo_bringup` — launch files + configs
- `rov_stereo_description` — URDF + TF
