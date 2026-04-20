cmake_minimum_required(VERSION 3.8)
project(rov_stereo_postproc)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(pcl_conversions REQUIRED)
find_package(PCL REQUIRED COMPONENTS common filters surface io)

add_executable(cloud_filter_node src/cloud_filter_node.cpp)
ament_target_dependencies(cloud_filter_node rclcpp sensor_msgs pcl_conversions)
target_link_libraries(cloud_filter_node ${PCL_LIBRARIES})
target_include_directories(cloud_filter_node PRIVATE ${PCL_INCLUDE_DIRS})

install(TARGETS cloud_filter_node
  DESTINATION lib/${PROJECT_NAME}
)

# Python nodes
install(PROGRAMS
  scripts/mesh_export_node.py
  scripts/web_viewer_node.py
  scripts/system_status_node.py
  scripts/lingbot_depth_node.py
  scripts/sgbm_depth_node.py
  DESTINATION lib/${PROJECT_NAME}
)

# Web viewer assets
install(DIRECTORY www/
  DESTINATION share/${PROJECT_NAME}/www
)

install(DIRECTORY launch config
  DESTINATION share/${PROJECT_NAME}
)

ament_package()
