#pragma once

#include <atomic>
#include <map>
#include <memory>
#include <optional>
#include <string>
#include <utility>
#include <vector>

#include <librealsense2/rs.hpp>
#include <opencv2/core.hpp>
#include <rclcpp/rclcpp.hpp>

#include <custom_msg/msg/compressed_rgbd.hpp>
#include <custom_msg/srv/camera_params.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <std_srvs/srv/set_bool.hpp>

#include "camera_cpp/camera_interface.hpp"

namespace camera_cpp
{

class CameraNode;

class RealSenseStereoCamera : public CameraInterface
{
public:
  explicit RealSenseStereoCamera(CameraNode * node);

  // Depth mode: 0 => Off, 1 => On
  void depth_callback(
    const std::shared_ptr<std_srvs::srv::SetBool::Request> request,
    std::shared_ptr<std_srvs::srv::SetBool::Response> response);

  std::optional<float> get_depth_scale();
  // A method to get the intrinsic camera matrix.
  std::optional<std::map<std::string, float>> get_intrinsics();
  // A method to get the distortion coefficients.
  std::vector<float> get_coeffs();
  // A method to get the depth data from the RealSense camera.
  cv::Mat get_depth();
  void camera_params_callback(
    const std::shared_ptr<custom_msg::srv::CameraParams::Request> request,
    std::shared_ptr<custom_msg::srv::CameraParams::Response> response);
  // A method to get the color image from the RealSense camera.
  cv::Mat get_image();
  std::pair<cv::Mat, cv::Mat> get_rgbd(
    rs2::spatial_filter & spatial, rs2::temporal_filter & temporal,
    rs2::hole_filling_filter & hole_filling);
  cv::Mat get_rgb();
  cv::Mat get_baw();

  void publish_feeds(const std::optional<std::string> & camera_id = std::nullopt) override;

  CameraNode * node;
  std::string serial_number;
  std::string info;
  std::string depth_request;
  rclcpp::Service<custom_msg::srv::CameraParams>::SharedPtr camera_info_service;
  std::optional<rs2::pipeline_profile> profile;
  rs2::pipeline pipe;
  rs2::config config;
  rs2::context context;
  rs2::device_list devices;
  rclcpp::Publisher<custom_msg::msg::CompressedRGBD>::SharedPtr color_depth_pub;
  rclcpp::Service<std_srvs::srv::SetBool>::SharedPtr depth_change;
  std::atomic<bool> depth_mode{false};
  std::shared_ptr<rs2::align> align;
};

}  // namespace camera_cpp
