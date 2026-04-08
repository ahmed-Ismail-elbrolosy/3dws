cmake_minimum_required(VERSION 3.8)
project(rov_stereo_sgm_gpu)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(stereo_msgs REQUIRED)
find_package(cv_bridge REQUIRED)
find_package(image_transport REQUIRED)
find_package(message_filters REQUIRED)
find_package(OpenCV REQUIRED)

# Check for CUDA OpenCV modules (optional — uses CPU StereoSGBM as fallback)
set(HAVE_CUDA_STEREO FALSE)
if(OpenCV_CUDA_VERSION OR EXISTS "${OpenCV_DIR}/../../../include/opencv4/opencv2/cudastereo.hpp")
  find_package(OpenCV COMPONENTS cudastereo cudaimgproc cudawarping QUIET)
  if(OpenCV_cudastereo_FOUND)
    set(HAVE_CUDA_STEREO TRUE)
    message(STATUS "OpenCV CUDA stereo modules found — GPU pipeline enabled")
  endif()
endif()

if(NOT HAVE_CUDA_STEREO)
  message(STATUS "OpenCV CUDA stereo NOT found — using CPU StereoSGBM fallback")
endif()

add_executable(sgm_gpu_node src/sgm_gpu_node.cpp)
ament_target_dependencies(sgm_gpu_node
  rclcpp
  sensor_msgs
  stereo_msgs
  cv_bridge
  image_transport
  message_filters
)
target_link_libraries(sgm_gpu_node ${OpenCV_LIBS})
target_include_directories(sgm_gpu_node PRIVATE
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  ${OpenCV_INCLUDE_DIRS}
)

if(HAVE_CUDA_STEREO)
  target_compile_definitions(sgm_gpu_node PRIVATE HAVE_CUDA_STEREO=1)
endif()

install(TARGETS sgm_gpu_node
  DESTINATION lib/${PROJECT_NAME}
)
install(DIRECTORY config launch
  DESTINATION share/${PROJECT_NAME}
)

ament_package()
