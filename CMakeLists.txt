cmake_minimum_required(VERSION 3.5)
project(pilsbot_depthai)

# Default to C99
if(NOT CMAKE_C_STANDARD)
  set(CMAKE_C_STANDARD 99)
endif()

# Default to C++14
if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 14)
endif()

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)

# GStreamer decodes the colour MJPEG on the robot (ADR 0004), so it is required
# by default. -DWITH_GSTREAMER=OFF builds without it (cv::imdecode fallback),
# e.g. on a desktop without the GStreamer dev packages.
option(WITH_GSTREAMER "Build mjpeg_node with the GStreamer MJPEG decoder" ON)
if(WITH_GSTREAMER)
  find_package(PkgConfig REQUIRED)
  pkg_check_modules(GST REQUIRED gstreamer-1.0 gstreamer-app-1.0 QUIET)
endif()
if(GST_FOUND)
  message(STATUS "Found GStreamer: ${GST_VERSION}")
  add_compile_definitions(HAVE_GSTREAMER=1)
endif()

find_package(backward_ros REQUIRED)
find_package(camera_info_manager REQUIRED)
find_package(cv_bridge REQUIRED)
find_package(depthai CONFIG REQUIRED)
find_package(depthai_ros_msgs REQUIRED)
find_package(depthai_bridge REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(stereo_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(vision_msgs REQUIRED)

set(dependencies
  camera_info_manager
  cv_bridge
  depthai_ros_msgs
  depthai_bridge
  rclcpp
  sensor_msgs
  stereo_msgs
  std_msgs
  vision_msgs
)

include_directories(
  include
  ${ament_INCLUDE_DIRS}
)

SET(LINKER_LIBS
  depthai::core
  opencv_imgproc
  opencv_highgui
  avcodec 
  avformat 
  avutil 
  avdevice 
  avfilter 
  swscale
)
if(GST_FOUND)
  list(APPEND LINKER_LIBS ${GST_LIBRARIES})
endif()

macro(dai_add_node_ros2 node_name node_src)
  add_executable("${node_name}" "${node_src}")

  target_link_libraries("${node_name}" ${LINKER_LIBS})
  if(GST_FOUND)
    target_include_directories("${node_name}" PRIVATE ${GST_INCLUDE_DIRS})
  endif()

  ament_target_dependencies("${node_name}"
                            ${dependencies})

endmacro()

# Calibration -> CameraInfo. camera_info.cpp needs no depthai, oak_calibration.cpp
# only depthai's CalibrationHandler; neither needs a device.
add_library(oak_camera_info STATIC src/camera_info.cpp src/oak_calibration.cpp)
set_target_properties(oak_camera_info PROPERTIES POSITION_INDEPENDENT_CODE ON)
target_include_directories(oak_camera_info PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>)
target_link_libraries(oak_camera_info depthai::core)
ament_target_dependencies(oak_camera_info sensor_msgs std_msgs)

# depthai capture time -> ROS stamp; needs neither depthai nor a device.
add_library(oak_device_clock STATIC src/device_clock.cpp)
set_target_properties(oak_device_clock PROPERTIES POSITION_INDEPENDENT_CODE ON)
target_include_directories(oak_device_clock PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>)
ament_target_dependencies(oak_device_clock rclcpp)

dai_add_node_ros2(rgb_stereo_node src/rgb_stereo_node.cpp)
# dai_add_node_ros2(h265_node src/h265_node.cpp)
dai_add_node_ros2(mjpeg_node src/mjpeg_node.cpp)
target_link_libraries(mjpeg_node oak_camera_info oak_device_clock)


if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  # the following line skips the linter which checks for copyrights
  # uncomment the line when a copyright and license is not present in all source files
  #set(ament_cmake_copyright_FOUND TRUE)
  # the following line skips cpplint (only works in a git repo)
  # uncomment the line when this package is not in a git repo
  #set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()

  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_camera_info test/test_camera_info.cpp)
  target_link_libraries(test_camera_info oak_camera_info)
  ament_add_gtest(test_oak_calibration test/test_oak_calibration.cpp)
  target_link_libraries(test_oak_calibration oak_camera_info)
  ament_add_gtest(test_device_clock test/test_device_clock.cpp)
  target_link_libraries(test_device_clock oak_device_clock)
endif()

install(TARGETS
  rgb_stereo_node
  # h265_node
  mjpeg_node
        DESTINATION lib/${PROJECT_NAME})

install(DIRECTORY launch/ DESTINATION share/${PROJECT_NAME}/launch
        FILES_MATCHING PATTERN "*.py")

ament_package()
