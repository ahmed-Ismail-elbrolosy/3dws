# ROV Stereo Topic Map

This map reflects the current runtime graph used by the workspace, with focus on RTAB-Map odometry and RViz digital twin visualization.

```mermaid
flowchart LR
  subgraph CAP["Capture + Preprocess"]
    CAM["stereo_camera_node"]
    SGM["sgm_gpu_node"]
    IMU["imu_usb_node"]
    MAD["imu_filter_madgwick_node"]
  end

  subgraph SLAM["Odometry + SLAM"]
    ODOM["stereo_odometry (rtabmap_odom)"]
    RTAB["rtabmap (rtabmap_slam)"]
  end

  subgraph POST["Postprocess"]
    CF["cloud_filter_node"]
    ME["mesh_export_node"]
    WV["web_viewer_node"]
    LD["lingbot_depth_node"]
    SGBM["sgbm_depth_node"]
    SS["system_status_node"]
  end

  subgraph VIZ["Visualization"]
    RSP["robot_state_publisher"]
    RVIZ["rviz2"]
    FOX["foxglove_bridge (optional)"]
  end

  CAM -->|"/rov/stereo/{left,right}/image_raw\n/rov/stereo/{left,right}/camera_info"| SGM
  SGM -->|"/rov/stereo/{left,right}/image_rect\n/rov/stereo/{left,right}/camera_info_rect\n/rov/stereo/disparity\n/rov/stereo/disparity/colorized\n/rov/stereo/depth"| ODOM

  IMU -->|"/rov/stereo/imu/data_raw\n/rov/stereo/imu/mag"| MAD
  MAD -->|"/rov/stereo/imu/data"| ODOM
  MAD -->|"/rov/stereo/imu/data (optional)"| RTAB

  ODOM -->|"/rov/stereo/rtabmap/odom"| RTAB
  RTAB -->|"/rov/stereo/rtabmap/cloud_map"| CF
  CF -->|"/rov/stereo/cloud_filtered"| ME
  SGM -->|"/rov/stereo/depth"| LD

  CAM -->|"/rov/stereo/{left,right}/image_raw\n/rov/stereo/{left,right}/camera_info"| SGBM
  SGBM -->|"/rov/stereo/{left,right}/image_rect\n/rov/stereo/{left,right}/camera_info_rect\n/rov/stereo/disparity/colorized\n/rov/stereo/depth\n/rov/stereo/sgbm/disparity\n/rov/stereo/sgbm/depth"| RVIZ
  SGBM -->|"/rov/stereo/{left,right}/image_rect\n/rov/stereo/{left,right}/camera_info_rect"| ODOM

  RTAB -->|"/rov/stereo/rtabmap/cloud_map"| RVIZ
  SGM -->|"/rov/stereo/left/image_rect\n/rov/stereo/right/image_rect\n/rov/stereo/disparity/colorized"| RVIZ
  LD -->|"/rov/stereo/depth_enhanced\n/rov/stereo/depth_enhanced/colorized"| RVIZ
  CF -->|"/rov/stereo/cloud_filtered"| RVIZ

  ODOM -->|"/tf: odom -> rov_base_link"| RVIZ
  RTAB -->|"/tf: map -> odom"| RVIZ
  RSP -->|"/robot_description\n/tf_static"| RVIZ

  RTAB -->|"/rov/stereo/rtabmap/cloud_map"| SS
  ODOM -->|"/rov/stereo/rtabmap/odom"| SS
  SS -->|"/rov/stereo/status"| FOX

  RTAB -->|"/rov/stereo/rtabmap/{grid_map,mapData,map_path}"| FOX
  SGM -->|"/rov/stereo/disparity\n/rov/stereo/disparity/colorized"| FOX
  ME -.->|"/rov/stereo/postproc/export_cloud\n/rov/stereo/postproc/export_mesh"| FOX
  WV -.->|"/rov/stereo/postproc/open_viewer"| FOX
```

## Odom + RViz Focus

- `stereo_odometry` publishes `/rov/stereo/rtabmap/odom` and TF `odom -> rov_base_link`.
- `rtabmap` publishes TF `map -> odom` for global correction.
- RViz currently renders the digital twin from these TF links plus `/rov/stereo/rtabmap/cloud_map`.
