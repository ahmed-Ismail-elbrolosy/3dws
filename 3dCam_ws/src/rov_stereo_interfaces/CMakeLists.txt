cmake_minimum_required(VERSION 3.8)
project(rov_stereo_interfaces)

find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(std_msgs REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/SystemStatus.msg"
  "srv/ExportMesh.srv"
  "srv/ExportCloud.srv"
  "srv/OpenViewer.srv"
  "srv/SetImuMode.srv"
  DEPENDENCIES std_msgs
)

ament_package()
