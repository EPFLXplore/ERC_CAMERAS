#pragma once

#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <vector>

#include <depthai/depthai.hpp>
#include <rclcpp/rclcpp.hpp>

#include <custom_msg/srv/camera_params.hpp>
#include <sensor_msgs/msg/compressed_image.hpp>
#include <std_srvs/srv/set_bool.hpp>

#include "camera_cpp/camera_interface.hpp"

namespace camera_cpp
{

class CameraNode;

class Oak1WStereoCamera : public CameraInterface
{
public:
  explicit Oak1WStereoCamera(CameraNode * node);

  // CameraInterface (hasattr) ------------------------------------------------
  bool has_open_device() const override {return true;}
  bool has_close_device() const override {return true;}
  bool has_destroy_ros_entities() const override {return true;}
  bool has_is_open() const override {return true;}
  bool has_is_healthy() const override {return true;}

  void open_device() override;
  void close_device() override;
  void destroy_ros_entities() override;
  bool is_open() override;
  bool is_healthy(double timeout_sec) override;
  void restart_device();

  void camera_params_callback(
    const std::shared_ptr<custom_msg::srv::CameraParams::Request> request,
    std::shared_ptr<custom_msg::srv::CameraParams::Response> response);
  std::vector<std::vector<float>> get_intrinsics();
  std::vector<float> get_coeffs();
  void publish_feeds(const std::optional<std::string> & devrule = std::nullopt) override;

  CameraNode * node;
  std::string serial;
  std::string ros_name;
  std::mutex device_lock;
  std::shared_ptr<dai::Device> device;
  std::shared_ptr<dai::DataOutputQueue> rgbQueue;
  std::vector<uint8_t> last_jpeg_data;
  std::optional<double> last_open_time;
  std::optional<double> last_frame_time;

  std::string info;
  rclcpp::Service<custom_msg::srv::CameraParams>::SharedPtr camera_info_service;
  bool flip_camera = false;
  int64_t max_exposure_us = 0;
  dai::Pipeline pipeline;
};

}  // namespace camera_cpp
