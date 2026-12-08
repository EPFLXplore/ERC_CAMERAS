#include "camera_cpp/camera_factory.hpp"

#include <memory>
#include <stdexcept>
#include <string>

#include "camera_cpp/camera_node.hpp"
#include "camera_cpp/cameras/monocular_camera.hpp"
#ifdef CAMERA_CPP_HAVE_DEPTHAI
#include "camera_cpp/cameras/oak1w_stereo_camera.hpp"
#include "camera_cpp/cameras/oakd_stereo_camera.hpp"
#endif
#ifdef CAMERA_CPP_HAVE_REALSENSE
#include "camera_cpp/cameras/realsense_stereo_camera.hpp"
#endif

// Python imports each camera module lazily and catches ModuleNotFoundError
// when its library (pyrealsense2 / depthai) is missing. In C++ the library is
// detected at build time (CMakeLists.txt); a camera whose library was not
// found is not compiled, and asking for it logs the same error and throws.

namespace camera_cpp
{

std::shared_ptr<CameraInterface> CameraFactory::create_camera(CameraNode * node)
{
  if (node->camera_type == "realsense_stereo") {
#ifdef CAMERA_CPP_HAVE_REALSENSE
    return std::make_shared<RealSenseStereoCamera>(node);
#else
    RCLCPP_ERROR(
      node->get_logger(),
      "RealSenseStereoCamera requires 'pyrealsense2' which is not installed.");
    throw std::runtime_error("No module named 'pyrealsense2' (librealsense2 not found at build time)");
#endif
  } else if (node->camera_type == "oak1w_stereo") {
#ifdef CAMERA_CPP_HAVE_DEPTHAI
    return std::make_shared<Oak1WStereoCamera>(node);
#else
    RCLCPP_ERROR(node->get_logger(), "Oak1WStereoCamera requires 'depthai' which is not installed.");
    throw std::runtime_error("No module named 'depthai' (depthai-core not found at build time)");
#endif
  } else if (node->camera_type == "oakd_stereo") {
#ifdef CAMERA_CPP_HAVE_DEPTHAI
    return std::make_shared<OakDStereoCamera>(node);
#else
    RCLCPP_ERROR(node->get_logger(), "OakDStereoCamera requires 'depthai' which is not installed.");
    throw std::runtime_error("No module named 'depthai' (depthai-core not found at build time)");
#endif
  } else if (node->camera_type == "monocular") {
    return std::make_shared<MonocularCamera>(node);
  } else {
    throw std::invalid_argument("Unknown camera type: " + node->camera_type);
  }
}

}  // namespace camera_cpp
