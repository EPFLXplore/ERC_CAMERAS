cmake_minimum_required(VERSION 3.8)
project(camera_cpp)

# C++ port of the `camera` (ament_python) package: same executables, same
# parameters, topics and services.

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()
set(CMAKE_CXX_STANDARD_REQUIRED ON)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic -Wno-deprecated-declarations) # No deprecated declarations because HIGH_DENSITY is deprecated in depthai 2.30.0, but it's what we need
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_lifecycle REQUIRED)
find_package(rcl_interfaces REQUIRED)
find_package(builtin_interfaces REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(custom_msg REQUIRED)
find_package(OpenCV REQUIRED COMPONENTS core imgproc imgcodecs videoio)

# Optional camera libraries. Python imports them lazily and the factory
# reports a missing module at runtime; here a camera whose library is not
# found is simply not compiled and the factory reports it the same way.
find_package(depthai CONFIG QUIET)
find_package(realsense2 QUIET)
find_package(PkgConfig QUIET)
if(PkgConfig_FOUND)
  pkg_check_modules(GST QUIET IMPORTED_TARGET gstreamer-1.0)
endif()

set(ROS_DEPS
  rclcpp
  rclcpp_lifecycle
  rcl_interfaces
  builtin_interfaces
  sensor_msgs
  std_msgs
  std_srvs
  custom_msg
)

# ---------------------------------------------------------------------------
# camera  (camera/camera_node.py + camera_factory.py + cameras/*)
# ---------------------------------------------------------------------------
set(CAMERA_SOURCES
  src/camera_node.cpp
  src/camera_factory.cpp
  src/cameras/monocular_camera.cpp
)
if(depthai_FOUND)
  list(APPEND CAMERA_SOURCES
    src/cameras/oakd_stereo_camera.cpp
    src/cameras/oak1w_stereo_camera.cpp
  )
else()
  message(WARNING "depthai not found: oakd_stereo / oak1w_stereo cameras are not built")
endif()
if(realsense2_FOUND)
  list(APPEND CAMERA_SOURCES src/cameras/realsense_stereo_camera.cpp)
else()
  message(WARNING "realsense2 not found: realsense_stereo camera is not built")
endif()

add_executable(camera ${CAMERA_SOURCES})
target_include_directories(camera PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
ament_target_dependencies(camera ${ROS_DEPS})
target_link_libraries(camera ${OpenCV_LIBS})
if(depthai_FOUND)
  target_compile_definitions(camera PRIVATE CAMERA_CPP_HAVE_DEPTHAI)
  target_link_libraries(camera depthai::opencv)
endif()
if(realsense2_FOUND)
  target_compile_definitions(camera PRIVATE CAMERA_CPP_HAVE_REALSENSE)
  target_link_libraries(camera realsense2::realsense2)
endif()

set(INSTALL_TARGETS camera)

# ---------------------------------------------------------------------------
# gst_camera_bridge  (camera/gst_camera_bridge.py)
# ---------------------------------------------------------------------------
if(GST_FOUND)
  add_executable(gst_camera_bridge src/gst_camera_bridge.cpp)
  ament_target_dependencies(gst_camera_bridge rclcpp rcl_interfaces sensor_msgs)
  target_link_libraries(gst_camera_bridge PkgConfig::GST)
  list(APPEND INSTALL_TARGETS gst_camera_bridge)
else()
  message(WARNING "gstreamer-1.0 (libgstreamer1.0-dev) not found: gst_camera_bridge is not built")
endif()

# ---------------------------------------------------------------------------
# Standalone scripts (camera/cameras/cs_camera_feed.py, camera/cameras/test.py)
# They were not console_scripts in setup.py; they are built as executables so
# they can still be run with `ros2 run camera_cpp ...`.
# ("test" is a reserved CMake target name, hence camera_test.)
# ---------------------------------------------------------------------------
if(depthai_FOUND AND GST_FOUND)
  add_executable(cs_camera_feed src/cameras/cs_camera_feed.cpp)
  target_link_libraries(cs_camera_feed depthai::opencv PkgConfig::GST)
  list(APPEND INSTALL_TARGETS cs_camera_feed)
endif()
if(depthai_FOUND)
  add_executable(camera_test src/cameras/test.cpp)
  target_link_libraries(camera_test depthai::opencv ${OpenCV_LIBS})
  list(APPEND INSTALL_TARGETS camera_test)
endif()

install(TARGETS ${INSTALL_TARGETS}
  DESTINATION lib/${PROJECT_NAME})

install(DIRECTORY launch configs
  DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  set(ament_cmake_copyright_FOUND TRUE)
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()
