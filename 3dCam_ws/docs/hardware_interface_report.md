# Hardware Interface Report — Phase 0 Gate

**Date:** 2026-04-13
**Status:** GO — camera path confirmed. IMU path pending hardware-in-loop test.

## Host

| Item | Value |
|------|-------|
| OS | Ubuntu 24.04 |
| Kernel | Linux 6.17.0-20-generic |
| ROS 2 | Jazzy |
| CUDA | 12.5 (nvcc V12.5.82) |
| NVIDIA driver | 535.288.01 |
| GPU | Quadro M1200 (compute 5.0, 4 GB VRAM) |

## ZED 2i — USB enumeration

| Item | Value |
|------|-------|
| USB ID | `2b03:f880` (STEREOLABS ZED 2i) |
| Bus / speed | 002:005, USB 3.0 (5 Gbps) |
| Interfaces | 2 × Video (UVC) — `uvcvideo` driver |
| Serial | OV0001 |
| Power | 512 mA (bus-powered) |
| Device nodes | `/dev/video0`, `/dev/video1` |
| Bus path | `usb-0000:00:14.0-5` |

### V4L2 formats (side-by-side YUYV)

| Mode | Size | FPS options |
|------|------|-------------|
| HD2K | 4416×1242 | 15 |
| HD1080 | 3840×1080 | 15, 30 |
| HD720 | 2560×720 | 15, 30, 60 |
| VGA | 1344×376 | 15, 30, 60, 100 |

Only pixel format offered: `YUYV` (YUYV 4:2:2). No MJPG. OpenCV handles conversion.

## Capture benchmark

`ros2 run rov_stereo_camera stereo_camera_node` at 2560×720 @ 30 FPS requested:

- Opened device successfully (`/dev/video0`).
- Measured publish rate on `/rov/stereo/left/image_raw`: **29.66 Hz** (std 5.2 ms, jitter 21–80 ms max).
- Left/right frames split from side-by-side YUYV frame, headers share stamp.

**Verdict:** Phase 1 exit criterion met at HD720/30. Proceed to calibration.

## IMU — pending

ZED 2i exposes the Bosch BMI088 IMU behind a vendor-specific USB interface
(not HID, not IIO). The only enumerated interfaces are the two UVC video
interfaces (see above). IMU access requires custom libusb reader — driver
is scaffolded in `rov_stereo_imu_usb/` but **not yet hardware-verified**.

**Action:** `imu_usb_node` must be run with `simulate:=false` and validated:
- gravity vector ≈ 9.81 m/s² at rest on one axis
- sample rate ≥ 200 Hz
- < 1 % packet loss

If native path fails → fall back to external IMU (BNO085, BMI270 breakout).

## CUDA toolkit verification

- `nvidia-smi` reports GPU idle, 7 MiB / 4096 MiB used, driver 535.288.01.
- `nvcc --version` shows 12.5.r12.5.
- `deviceQuery` not yet run — libSGM build from source will exercise CUDA stack.

## Exit criteria

| Criterion | Status |
|-----------|--------|
| Camera stream at HD720 side-by-side | PASS |
| IMU path confirmed OR fallback wired | PENDING (scaffold exists, hardware test not run) |
| CUDA toolkit functional | PASS (toolchain installed, runtime not yet stressed) |
| Documented in `docs/hardware_interface_report.md` | PASS |

Gate: **conditional GO** — camera pipeline clear, IMU remains the unresolved
risk item and must be closed before Phase 6 (RTAB-Map with IMU fusion).
