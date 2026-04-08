cmake_minimum_required(VERSION 3.8)
project(rov_vslam)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(cv_bridge REQUIRED)
find_package(OpenCV REQUIRED)

add_executable(sbs_splitter_node src/sbs_splitter_node.cpp)
target_include_directories(sbs_splitter_node PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
target_compile_features(sbs_splitter_node PUBLIC c_std_99 cxx_std_17)

ament_target_dependencies(
  sbs_splitter_node
  rclcpp
  sensor_msgs
  cv_bridge
  OpenCV
)

install(TARGETS sbs_splitter_node
  DESTINATION lib/${PROJECT_NAME})

install(
  DIRECTORY launch config rviz
  DESTINATION share/${PROJECT_NAME}
)

ament_package()