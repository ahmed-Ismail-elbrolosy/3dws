# Stereo calibration files

Per-eye CameraInfo YAMLs consumed by `camera_info_manager` in
`rov_stereo_camera`. Loaded via launch params `camera_info_url_left` /
`camera_info_url_right`.

## Included (placeholder, nominal values)

- `left_hd720.yaml`, `right_hd720.yaml` — uncalibrated identity rectification.
  Right projection matrix uses nominal baseline −120 mm × f/px (Tx ≈ −84 px
  at f = 700 px). **Do not use for metric 3D reconstruction** — replace with
  real calibration output before running RTAB-Map in production.

## Producing real calibration

Use the helper script:

```bash
ros2 run rov_stereo_camera stereo_camera_node &
python3 src/rov_stereo_tools/scripts/calibrate_stereo.py \
    --size 9x6 --square 0.025 \
    --out src/rov_stereo_camera/config/calibration/
```

The script captures N stereo pairs from `/rov/stereo/left|right/image_raw`,
runs OpenCV `stereoCalibrate`, writes `left_hd720.yaml` / `right_hd720.yaml`
with rectified P matrices, and reports mean reprojection error. Target
< 0.5 px.

## Underwater note

Refraction through the ROV dome port shifts effective intrinsics. Re-run
calibration with the housing installed, or apply a refraction correction
model (see `kalibr` + `underwater-aware` calibration literature).
