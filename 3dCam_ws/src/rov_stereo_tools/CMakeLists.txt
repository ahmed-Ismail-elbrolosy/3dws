cmake_minimum_required(VERSION 3.8)
project(rov_stereo_tools)

find_package(ament_cmake REQUIRED)

install(PROGRAMS
  scripts/calibrate_stereo.py
  scripts/validate_tf.py
  scripts/export_cloud.py
  scripts/monitor_odom_imu.py
  scripts/record_bag.sh
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()
