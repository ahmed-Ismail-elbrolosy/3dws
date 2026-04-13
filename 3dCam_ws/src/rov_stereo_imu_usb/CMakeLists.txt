cmake_minimum_required(VERSION 3.8)
project(rov_stereo_imu_usb)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(PkgConfig REQUIRED)
pkg_check_modules(HIDAPI REQUIRED hidapi-libusb)

# zed-open-capture: pre-built with its own CMake (sensors only, no video)
set(ZOC_DIR ${CMAKE_CURRENT_SOURCE_DIR}/../third_party/zed-open-capture)
set(ZOC_LIB ${ZOC_DIR}/build/libzed_open_capture.so)

add_executable(imu_usb_node src/imu_usb_node.cpp)
ament_target_dependencies(imu_usb_node rclcpp sensor_msgs)
target_compile_definitions(imu_usb_node PRIVATE SENSORS_MOD_AVAILABLE)
target_include_directories(imu_usb_node PRIVATE
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  ${ZOC_DIR}/include
  ${HIDAPI_INCLUDE_DIRS}
)
target_link_libraries(imu_usb_node ${ZOC_LIB})

install(TARGETS imu_usb_node
  DESTINATION lib/${PROJECT_NAME}
)
install(FILES ${ZOC_LIB}
  DESTINATION lib
)
install(DIRECTORY launch config
  DESTINATION share/${PROJECT_NAME}
)

ament_package()
