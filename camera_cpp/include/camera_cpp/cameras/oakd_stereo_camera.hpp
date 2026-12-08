#pragma once

#include <atomic>
#include <deque>
#include <map>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <utility>
#include <vector>

#include <depthai/depthai.hpp>
#include <opencv2/core.hpp>
#include <rclcpp/rclcpp.hpp>

#include <custom_msg/srv/camera_params.hpp>
#include <sensor_msgs/msg/compressed_image.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <std_msgs/msg/bool.hpp>
#include <std_msgs/msg/float32.hpp>
#include <std_msgs/msg/string.hpp>
#include <std_srvs/srv/set_bool.hpp>

#include "camera_cpp/camera_interface.hpp"

namespace camera_cpp
{

class CameraNode;

//---------------------------- OAK-D Stereo Camera Class -------------------
// This code is meant to be used by the HDS team
// With an oakd-lite or oakd-pro camera, it will stream the RGB and depth images to the rover
//
// If nav need to use an oak camera, you will need to either create a new class or make the necessary modifications
// to this class to make it work with the nav cameras.
// As nav use neither depth nor the res switch

class OakDStereoCamera : public CameraInterface
{
public:
  using ColorResolution = dai::ColorCameraProperties::SensorResolution;
  using MonoResolution = dai::MonoCameraProperties::SensorResolution;
  using Size = std::pair<int, int>;

  explicit OakDStereoCamera(CameraNode * node);

  // CameraInterface (hasattr) ------------------------------------------------
  bool has_open_device() const override {return true;}
  bool has_close_device() const override {return true;}
  bool has_destroy_ros_entities() const override {return true;}

  void open_device() override;
  void _open_device();
  bool _reconnect(const std::string & reason);
  void close_device() override;
  void stop();
  void restart_device();
  void destroy_ros_entities() override;
  void switch_resolution_callback(const std_msgs::msg::String::SharedPtr msg);

  //---------------------------- Callbacks -------------------
  void depth_callback(
    const std::shared_ptr<std_srvs::srv::SetBool::Request> request,
    std::shared_ptr<std_srvs::srv::SetBool::Response> response);
  void camera_params_callback(
    const std::shared_ptr<custom_msg::srv::CameraParams::Request> request,
    std::shared_ptr<custom_msg::srv::CameraParams::Response> response);

  //---------------------------- Publishing -------------------
  static std::shared_ptr<dai::ImgFrame> _latest(
    const std::shared_ptr<dai::DataOutputQueue> & queue);
  builtin_interfaces::msg::Time _capture_stamp(
    const std::shared_ptr<dai::ImgFrame> & packet, const std::string & tag);
  std::optional<sensor_msgs::msg::CompressedImage> _encode_jpeg_msg(
    const std::shared_ptr<dai::ImgFrame> & packet, int quality);
  std::optional<sensor_msgs::msg::CompressedImage> _jpeg_packet_to_msg(
    const std::shared_ptr<dai::ImgFrame> & packet);
  std::pair<size_t, bool> publish_rgb_external();
  void publish_rgb_internal();
  sensor_msgs::msg::Image publish_image(
    const cv::Mat & frame,
    const std::optional<builtin_interfaces::msg::Time> & stamp = std::nullopt);
  void publish_depths();
  void publish_feeds(const std::optional<std::string> & devrule = std::nullopt) override;
  void publish_feeds(
    const std::optional<std::string> & devrule, const std::atomic<bool> * stop_event);

  //---------------------------- Pipeline management -------------------
  int _set_current_resolution(const std::string & resolution);
  void _update_pipeline(const std_msgs::msg::String & rgb_resolution);
  void set_resolution_from_name();
  void set_resolution();
  void _build_pipeline();
  void _build_ext_manip();

  // ------------------- Attributes -------------------
  CameraNode * node;

  std::map<std::string, ColorResolution> RGB_RESOLUTION_MAP;
  // "0P": None -> no depth, only RGB
  std::map<std::string, std::optional<MonoResolution>> MONO_RESOLUTION_MAP;

  std::vector<std::string> string_array;
  std::vector<int64_t> int_array;

  std::string info;
  std::string depth_request;
  std::string depth_topic_string;
  std::string topic_internal_pub;
  std::vector<std::string> rgbResolution_name;
  std::vector<std::string> monoResolution_name;
  std::string depth_avg_topic_string;
  std::string resolution_topic;
  std::vector<int64_t> fps_depth;
  std::vector<int64_t> fps_external;
  std::vector<int64_t> number_of_frames_to_average;

  rclcpp::Service<std_srvs::srv::SetBool>::SharedPtr depth_change;
  std::atomic<bool> depth_mode{false};

  std::string state_depth_topic;
  bool flip_camera = false;
  int64_t max_exposure_us = 0;
  std::vector<int64_t> fps_internal;

  rclcpp::Service<custom_msg::srv::CameraParams>::SharedPtr camera_info_service;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr resolution_sub;

  // ------------------- Publishers -------------------
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr state_depth;
  rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr depth_pubs;
  rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr depth_avg_pubs;
  rclcpp::Publisher<sensor_msgs::msg::CompressedImage>::SharedPtr cam_pubs;
  rclcpp::Publisher<sensor_msgs::msg::CompressedImage>::SharedPtr cam_internal_pubs;
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr cam_params_switch_pub;

  // ------------------- Device and pipeline -------------------
  std::shared_ptr<dai::Pipeline> pipeline;
  dai::CameraBoardSocket rgbCamSocket = dai::CameraBoardSocket::CAM_A;
  int current = 0;
  ColorResolution rgbResolution = ColorResolution::THE_1080_P;
  std::optional<MonoResolution> monoResolution;   // nullopt = "0P" (no depth)
  std::deque<cv::Mat> previous_frames;
  size_t previous_frames_maxlen = 0;              // deque(maxlen=...)

  Size CS_resolution;
  int CS_compression_quality = 15;
  bool internal_hw_encode = true;
  bool ext_from_preview = true;
  int internal_quality = 95;

  bool extended_disparity = true;
  bool subpixel = false;
  float IRdot = 0;

  std::optional<Size> rgb_res;
  std::optional<Size> depth_res;

  // Python's RESOLUTION_MAP mixes RGB and mono enum keys in one dict; a C++
  // map needs a single key type, so it is split in two.
  std::map<ColorResolution, Size> RESOLUTION_MAP_RGB;
  std::map<std::optional<MonoResolution>, std::optional<Size>> RESOLUTION_MAP_MONO;

  // Pipeline nodes
  std::shared_ptr<dai::node::ColorCamera> camRgb;
  std::shared_ptr<dai::node::MonoCamera> left;
  std::shared_ptr<dai::node::MonoCamera> right;
  std::shared_ptr<dai::node::StereoDepth> stereo;
  std::vector<std::shared_ptr<dai::node::XLinkOut>> queues;
  std::shared_ptr<dai::node::VideoEncoder> videoEnc;
  std::shared_ptr<dai::node::ImageManip> manip;

  // ------------------- Runtime state -------------------
  std::shared_ptr<dai::Device> device;
  std::shared_ptr<dai::DataOutputQueue> rgb_queue;
  std::shared_ptr<dai::DataOutputQueue> rgb_ext_queue;
  std::shared_ptr<dai::DataOutputQueue> depth_queue;
  std::recursive_mutex _dev_lock;
  cv::Mat depth_frame;
  std::optional<double> last_open_time;
  std::optional<double> last_frame_time;

  // reconnect backoff
  double _reconnect_delay_s = 1.0;
  double _reconnect_max_delay_s = 10.0;
  double _watchdog_timeout_s = 3.0;

  std::map<std::string, double> _lat_log_t;
};

}  // namespace camera_cpp
