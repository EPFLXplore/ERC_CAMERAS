#include "camera_cpp/cameras/oakd_stereo_camera.hpp"

#include <algorithm>
#include <chrono>
#include <cstring>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

#include <depthai/utility/Clock.hpp>
#include <opencv2/core.hpp>
#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>

#include "camera_cpp/camera_node.hpp"
#include "camera_cpp/utils.hpp"

namespace camera_cpp
{

// Python prints enums as "SensorResolution.THE_4_K" / "UsbSpeed.SUPER".
static std::string to_string(dai::ColorCameraProperties::SensorResolution r)
{
  using R = dai::ColorCameraProperties::SensorResolution;
  switch (r) {
    case R::THE_1080_P: return "SensorResolution.THE_1080_P";
    case R::THE_4_K: return "SensorResolution.THE_4_K";
    default: return "SensorResolution." + std::to_string(static_cast<int>(r));
  }
}

static std::string to_string(dai::UsbSpeed s)
{
  switch (s) {
    case dai::UsbSpeed::UNKNOWN: return "UsbSpeed.UNKNOWN";
    case dai::UsbSpeed::LOW: return "UsbSpeed.LOW";
    case dai::UsbSpeed::FULL: return "UsbSpeed.FULL";
    case dai::UsbSpeed::HIGH: return "UsbSpeed.HIGH";
    case dai::UsbSpeed::SUPER: return "UsbSpeed.SUPER";
    case dai::UsbSpeed::SUPER_PLUS: return "UsbSpeed.SUPER_PLUS";
  }
  return "UsbSpeed." + std::to_string(static_cast<int>(s));
}

OakDStereoCamera::OakDStereoCamera(CameraNode * node)
{
  // ------------------- Defining parameters -------------------
  this->node = node;

  this->RGB_RESOLUTION_MAP = {
    {"1080P", dai::ColorCameraProperties::SensorResolution::THE_1080_P},
    {"4K", dai::ColorCameraProperties::SensorResolution::THE_4_K},
  };

  this->MONO_RESOLUTION_MAP = {
    {"400P", dai::MonoCameraProperties::SensorResolution::THE_400_P},
    {"480P", dai::MonoCameraProperties::SensorResolution::THE_480_P},
    {"0P", std::nullopt},  // No depth, only RGB
  };

  this->string_array = {"", ""};
  this->int_array = {0, 0};

  this->node->declare_parameter("info", this->node->default_);
  this->info = this->node->get_parameter("info").as_string();

  this->node->declare_parameter("depth_req", this->node->default_);
  this->depth_request =
    this->node->get_parameter("depth_req").as_string();

  this->node->declare_parameter("depth", this->node->default_);
  this->depth_topic_string =
    this->node->get_parameter("depth").as_string();

  this->node->declare_parameter("topic_internal_pub", this->node->default_);
  this->topic_internal_pub =
    this->node->get_parameter("topic_internal_pub").as_string();

  this->node->declare_parameter("rgb_resolution", this->string_array);
  this->rgbResolution_name =
    this->node->get_parameter("rgb_resolution").as_string_array();

  this->node->declare_parameter("mono_resolution", this->string_array);
  this->monoResolution_name =
    this->node->get_parameter("mono_resolution").as_string_array();

  this->node->declare_parameter("depth_avg", this->node->default_);
  this->depth_avg_topic_string =
    this->node->get_parameter("depth_avg").as_string();

  this->node->declare_parameter("topic_resolution", this->node->default_);
  this->resolution_topic =
    this->node->get_parameter("topic_resolution").as_string();

  this->node->declare_parameter("fps_depth", this->int_array);
  this->fps_depth =
    this->node->get_parameter("fps_depth").as_integer_array();

  this->node->declare_parameter("fps_external", this->int_array);
  this->fps_external =
    this->node->get_parameter("fps_external").as_integer_array();

  this->node->declare_parameter("number_of_frames_to_average", this->int_array);
  this->number_of_frames_to_average =
    this->node->get_parameter("number_of_frames_to_average").as_integer_array();

  this->depth_change = this->node->create_service<std_srvs::srv::SetBool>(
    this->depth_request,
    std::bind(
      &OakDStereoCamera::depth_callback, this,
      std::placeholders::_1, std::placeholders::_2));
  this->depth_mode = false;

  this->node->declare_parameter("state_depth", std::string(""));
  this->state_depth_topic =
    this->node->get_parameter("state_depth").as_string();

  this->node->declare_parameter("flip_camera", false);
  this->flip_camera =
    this->node->get_parameter("flip_camera").as_bool();
  // we set max exposure time to avoid motion blur when the arm moves
  // WARNING: too low --> too much pepper noise, too high --> motion blur
  this->max_exposure_us =
    this->node->get_parameter("max_exposure_us").as_int();

  this->node->declare_parameter("current_resolution", std::string("1080P"));
  std::string current_resolution =
    this->node->get_parameter("current_resolution").as_string();

  this->node->declare_parameter("fps_internal", this->int_array);
  this->fps_internal =
    this->node->get_parameter("fps_internal").as_integer_array();

  this->camera_info_service = this->node->create_service<custom_msg::srv::CameraParams>(
    this->info,
    std::bind(
      &OakDStereoCamera::camera_params_callback, this,
      std::placeholders::_1, std::placeholders::_2));

  this->resolution_sub = this->node->create_subscription<std_msgs::msg::String>(
    this->resolution_topic, 10,
    std::bind(&OakDStereoCamera::switch_resolution_callback, this, std::placeholders::_1));

  // ------------------- Publishers -------------------
  this->state_depth = this->node->create_plain_publisher<std_msgs::msg::Bool>(
    this->state_depth_topic, rclcpp::QoS(1));
  this->depth_pubs = this->node->create_plain_publisher<sensor_msgs::msg::Image>(
    this->depth_topic_string, this->node->qos_profile);
  this->depth_avg_pubs = this->node->create_plain_publisher<sensor_msgs::msg::Image>(
    this->depth_avg_topic_string, this->node->qos_profile);
  this->cam_pubs = this->node->create_plain_publisher<sensor_msgs::msg::CompressedImage>(
    this->node->publisher_topic, this->node->qos_profile);
  this->cam_internal_pubs = this->node->create_plain_publisher<sensor_msgs::msg::CompressedImage>(
    this->topic_internal_pub, this->node->qos_profile);

  this->cam_params_switch_pub = this->node->create_plain_publisher<std_msgs::msg::Bool>(
    "/HD/camera/params_switch", this->node->qos_profile);

  // ------------------- Device and pipeline init -------------------
  this->pipeline = std::make_shared<dai::Pipeline>();  // Pipeline built with _build_pipeline()

  //# ---------- Camera parameters ----------
  this->rgbCamSocket = dai::CameraBoardSocket::CAM_A;
  this->current = this->_set_current_resolution(current_resolution);
  RCLCPP_INFO_STREAM(this->node->get_logger(), "Current resolution set to " << this->current);
  RCLCPP_INFO_STREAM(
    this->node->get_logger(), "RGB Resolution name: " << repr_list(this->rgbResolution_name));
  this->set_resolution_from_name();  // Converts string to dai.CameraProperties.SensorResolution

  this->previous_frames.clear();
  this->previous_frames_maxlen =
    static_cast<size_t>(std::max<int64_t>(0, this->number_of_frames_to_average.at(this->current)));

  this->CS_resolution = {512, 288};
  this->CS_compression_quality = 15;   // host cv2 JPEG on the small 512x288 frame (cheap)
  // Internal full-res feed: encode JPEG on the OAK's hardware MJPEG block
  // (True) or on the host with cv2 (False). Host encoding of 4K costs
  // ~90 ms/frame on one core, so it caps 4K at ~10 FPS.
  this->internal_hw_encode = true;
  // External 512x288 feed: take it from ColorCamera.preview (downscaled by
  // the ISP, ~free) instead of an ImageManip resizing every 4K frame, which
  // competes with StereoDepth/encoder for the OAK's SHAVE/CMX resources.
  this->ext_from_preview = true;
  if (this->rgbResolution == dai::ColorCameraProperties::SensorResolution::THE_4_K) {
    this->internal_quality = 85;  // limit value before fps drop = 90
  } else {
    this->internal_quality = 95;  // default value
  }

  //## ------------ For HDS --------------
  // For Nav it should be the other way around
  this->extended_disparity = true;  // divides minimum depth by 2
  this->subpixel = !this->extended_disparity;  // incompatible with extended_disparity, better for long range (over 3m) but worse for close objects
  this->IRdot = 0;  // Only useful indoors and if Oak-D pro is used (between 0 and 1)
  //## -----------------------------------
  //# ---------- End parameters ----------

  this->rgb_res = std::nullopt;
  this->depth_res = std::nullopt;

  this->RESOLUTION_MAP_RGB = {
    {dai::ColorCameraProperties::SensorResolution::THE_1080_P, {1920, 1080}},
    {dai::ColorCameraProperties::SensorResolution::THE_4_K, {3840, 2160}},
  };
  this->RESOLUTION_MAP_MONO = {
    {dai::MonoCameraProperties::SensorResolution::THE_400_P, Size{640, 400}},
    {dai::MonoCameraProperties::SensorResolution::THE_480_P, Size{640, 480}},
    {std::nullopt, std::nullopt},  // No depth, only RGB
  };
  // affect the resolution size to rgb_res and depth_res
  this->set_resolution();

  this->_build_pipeline();

  // ------------------- Runtime state -------------------
  this->device = nullptr;
  this->rgb_queue = nullptr;
  this->rgb_ext_queue = nullptr;
  this->depth_queue = nullptr;

  // reconnect backoff
  this->_reconnect_delay_s = 1.0;
  this->_reconnect_max_delay_s = 10.0;
  this->_watchdog_timeout_s = 3.0;
}

void OakDStereoCamera::open_device()
{
  std::lock_guard<std::recursive_mutex> lock(this->_dev_lock);
  if (this->device == nullptr) {
    this->_open_device();
  }
}

/**
 * Open device + queues.
 * IMPORTANT: stop forcing SUPER_PLUS; many systems will drop link after a few seconds.
 * We'll prefer SUPER and only try SUPER_PLUS second (optional).
 */
void OakDStereoCamera::_open_device()
{
  std::string last_err = "None";
  std::shared_ptr<dai::Device> dev;

  // Prefer SUPER (USB3) for stability; try SUPER_PLUS as a second attempt.
  for (auto speed : {dai::UsbSpeed::SUPER_PLUS, dai::UsbSpeed::SUPER, dai::UsbSpeed::HIGH}) {
    try {
      dev = std::make_shared<dai::Device>(*this->pipeline, speed);

      // --- To see what is slowing the feeds ---
      // dev->setLogLevel(dai::LogLevel::INFO);
      // dev->setLogOutputLevel(dai::LogLevel::INFO);

      // Keep queues small to avoid backlog/latency and reduce host pressure
      this->rgb_queue = dev->getOutputQueue("rgb", 1, false);
      this->rgb_ext_queue = dev->getOutputQueue("rgb_ext", 1, false);
      if (this->depth_res.has_value()) {
        this->depth_queue = dev->getOutputQueue("depth", 1, false);
      }

      // IR dot projector (best effort)
      try {
        dev->setIrLaserDotProjectorIntensity(this->IRdot);
      } catch (const std::exception &) {
        RCLCPP_WARN(this->node->get_logger(), "No laser projector found on device.");
      }

      this->device = dev;
      RCLCPP_INFO_STREAM(
        this->node->get_logger(),
        "DepthAI device opened. Requested max USB speed: " << to_string(speed) <<
          ", actual negotiated speed: " << to_string(dev->getUsbSpeed()));
      return;
    } catch (const std::exception & e) {
      last_err = e.what();
      try {
        if (dev != nullptr) {
          dev->close();
        }
      } catch (const std::exception &) {
      }
    }
  }

  throw std::runtime_error(
          "Failed to open DepthAI device / start pipeline: " + last_err);
}

bool OakDStereoCamera::_reconnect(const std::string & reason)
{
  // Close and reopen with bounded backoff. Keep failures inside the
  // camera thread so one bad reconnect attempt doesn't kill streaming.
  RCLCPP_WARN_STREAM(this->node->get_logger(), "DepthAI reconnecting (" << reason << ") ...");
  this->close_device();
  sleep_s(this->_reconnect_delay_s);
  try {
    {
      std::lock_guard<std::recursive_mutex> lock(this->_dev_lock);
      if (this->device == nullptr) {
        this->_open_device();
      }
    }
    this->_reconnect_delay_s = 1.0;
    return true;
  } catch (const std::exception & e) {
    RCLCPP_ERROR_STREAM(this->node->get_logger(), "DepthAI reconnect failed: " << e.what());
    this->_reconnect_delay_s = std::min(
      this->_reconnect_delay_s * 2.0, this->_reconnect_max_delay_s);
    return false;
  }
}

void OakDStereoCamera::close_device()
{
  std::lock_guard<std::recursive_mutex> lock(this->_dev_lock);
  try {
    if (this->device != nullptr) {
      this->device->close();
    }
  } catch (const std::exception & e) {
    RCLCPP_WARN_STREAM(this->node->get_logger(), "DepthAI close() failed: " << e.what());
  }
  // finally:
  this->device = nullptr;
  this->rgb_queue = nullptr;
  this->rgb_ext_queue = nullptr;
  this->depth_queue = nullptr;
  this->depth_frame = cv::Mat();
  this->last_open_time = std::nullopt;
  this->last_frame_time = std::nullopt;
}

void OakDStereoCamera::stop()
{
  this->close_device();
}

void OakDStereoCamera::restart_device()
{
  this->close_device();
  this->open_device();
}

void OakDStereoCamera::destroy_ros_entities()
{
  if (this->depth_change != nullptr) {
    this->depth_change = nullptr;   // destroy_service
  }

  if (this->camera_info_service != nullptr) {
    this->camera_info_service = nullptr;
  }

  if (this->resolution_sub != nullptr) {
    this->resolution_sub = nullptr;   // destroy_subscription
  }

  if (this->state_depth != nullptr) {
    this->state_depth = nullptr;   // destroy_publisher
  }

  if (this->depth_pubs != nullptr) {
    this->depth_pubs = nullptr;
  }

  if (this->depth_avg_pubs != nullptr) {
    this->depth_avg_pubs = nullptr;
  }

  if (this->cam_pubs != nullptr) {
    this->cam_pubs = nullptr;
  }

  if (this->cam_internal_pubs != nullptr) {
    this->cam_internal_pubs = nullptr;
  }

  if (this->cam_params_switch_pub != nullptr) {
    this->cam_params_switch_pub = nullptr;
  }
}

void OakDStereoCamera::switch_resolution_callback(const std_msgs::msg::String::SharedPtr msg)
{
  int new_ = this->_set_current_resolution(msg->data);
  if (this->rgbResolution_name.at(new_) != this->rgbResolution_name.at(this->current)) {
    RCLCPP_INFO_STREAM(this->node->get_logger(), "Switching resolution to " << msg->data);
    RCLCPP_INFO_STREAM(
      this->node->get_logger(),
      "Current resolution is " << this->rgbResolution_name.at(this->current));
    std::lock_guard<std::recursive_mutex> lock(this->_dev_lock);
    this->close_device();
    this->_update_pipeline(*msg);
    this->_open_device();
    std_msgs::msg::Bool switched;
    switched.data = true;
    this->cam_params_switch_pub->publish(switched);
  }
}

//---------------------------- Callbacks -------------------
void OakDStereoCamera::depth_callback(
  const std::shared_ptr<std_srvs::srv::SetBool::Request> request,
  std::shared_ptr<std_srvs::srv::SetBool::Response> response)
{
  this->depth_mode = request->data;
  response->success = true;
  std_msgs::msg::Bool state;
  state.data = this->depth_mode;
  this->state_depth->publish(state);
  if (this->depth_mode) {
    RCLCPP_INFO(this->node->get_logger(), "Starting to publish depth:");
  }
}


void OakDStereoCamera::camera_params_callback(
  const std::shared_ptr<custom_msg::srv::CameraParams::Request> request,
  std::shared_ptr<custom_msg::srv::CameraParams::Response> response)
{
  (void)request;
  dai::CalibrationHandler calib;
  std::vector<float> distortion_coefficients;
  {
    std::lock_guard<std::recursive_mutex> lock(this->_dev_lock);
    if (this->device == nullptr) {
      try {
        this->_open_device();
      } catch (const std::exception & e) {
        RCLCPP_ERROR_STREAM(
          this->node->get_logger(), "Failed to open device for camera params: " << e.what());
      }
      if (this->device == nullptr) {
        RCLCPP_ERROR(
          this->node->get_logger(), "Failed to get camera parameters: device not connected.");
        return;
      }
    }

    try {
      calib = this->device->readCalibration();
      distortion_coefficients = calib.getDistortionCoefficients(this->rgbCamSocket);
    } catch (const std::runtime_error & e) {
      RCLCPP_ERROR_STREAM(
        this->node->get_logger(), "Device disconnected while reading calibration: " << e.what());
      this->device = nullptr;
      this->rgb_queue = nullptr;
      this->rgb_ext_queue = nullptr;
      this->depth_queue = nullptr;
      this->depth_frame = cv::Mat();
      return;
    }
  }

  if (this->rgb_res.has_value()) {
    const auto rgb_res = this->rgb_res.value();
    std::vector<std::vector<float>> intrinsics_f =
      calib.getCameraIntrinsics(this->rgbCamSocket, rgb_res.first, rgb_res.second);
    std::vector<std::vector<double>> intrinsics;
    for (const auto & row : intrinsics_f) {
      intrinsics.emplace_back(row.begin(), row.end());
    }

    if (intrinsics[0][0] == 0 || intrinsics[1][1] == 0 || intrinsics[0][2] == 0 ||
      intrinsics[1][2] == 0)
    {
      RCLCPP_WARN(this->node->get_logger(), "Camera intrinsics not found, using default values.");
      // default factory setting for calibrations of OAK-D pro not calibrated by hand for 1920/1080 full baka scaled with resolution
      response->fx = 1516.3 * rgb_res.first / 1920;
      response->fy = 1516.4 * rgb_res.second / 1080;
      response->cx = 949.3 * rgb_res.first / 1920;
      response->cy = 564.4 * rgb_res.second / 1080;
      response->distortion_coefficients = {1.23231707e+01, -1.15954918e+02, 7.17240968e-04,
        1.20075652e-04, 4.35855652e+02, 1.20713158e+01, -1.14148094e+02, 4.28597443e+02,
        0.00000000e+00, 0.00000000e+00, 0.00000000e+00, 0.00000000e+00, 1.37381395e-03,
        -5.79341940e-05};
    } else {
      RCLCPP_INFO(this->node->get_logger(), "Camera intrinsics found, using them.");
      RCLCPP_INFO_STREAM(
        this->node->get_logger(),
        "fx =" << intrinsics[0][0] << ", fy =" << intrinsics[1][1] <<
          ", cx =" << intrinsics[0][2] << ", cy =" << intrinsics[1][2]);
      response->fx = intrinsics[0][0];
      response->fy = intrinsics[1][1];
      response->cx = intrinsics[0][2];
      response->cy = intrinsics[1][2];
      response->distortion_coefficients.assign(
        distortion_coefficients.begin(), distortion_coefficients.end());

      RCLCPP_INFO_STREAM(
        this->node->get_logger(),
        "distortion_coefficients: " << str_list(distortion_coefficients));
    }

    response->rgb_w = static_cast<uint16_t>(rgb_res.first);
    response->rgb_h = static_cast<uint16_t>(rgb_res.second);
  } else {
    RCLCPP_ERROR(
      this->node->get_logger(), "Failed to get intrinsics, resolution not in map or not set");
    return;
  }

  if (this->depth_res.has_value()) {
    response->depth_w = static_cast<uint16_t>(this->depth_res->first);
    response->depth_h = static_cast<uint16_t>(this->depth_res->second);
    response->depth_scale = 0.001;
  } else {
    response->depth_w = 0;
    response->depth_h = 0;
    response->depth_scale = 0.0;
  }
}

//---------------------------- Publishing -------------------
/** Drain a queue and return only the freshest packet (or None). */
std::shared_ptr<dai::ImgFrame> OakDStereoCamera::_latest(
  const std::shared_ptr<dai::DataOutputQueue> & queue)
{
  auto packets = queue->tryGetAll<dai::ImgFrame>();
  return !packets.empty() ? packets.back() : nullptr;
}

/**
 * ROS stamp of the moment the frame was captured on the OAK (not when
 * it was published), and a log of the capture->host latency every 2 s.
 */
builtin_interfaces::msg::Time OakDStereoCamera::_capture_stamp(
  const std::shared_ptr<dai::ImgFrame> & packet, const std::string & tag)
{
  rclcpp::Time now = this->node->get_clock()->now();
  double lat = 0.0;
  try {
    lat = std::chrono::duration<double>(dai::Clock::now() - packet->getTimestamp()).count();
  } catch (const std::exception &) {
    return now;
  }
  double t = monotonic();
  auto it = this->_lat_log_t.find(tag);
  if (t - (it != this->_lat_log_t.end() ? it->second : 0.0) > 2.0) {
    this->_lat_log_t[tag] = t;
    // RCLCPP_INFO_STREAM(this->node->get_logger(), "[latency] " << tag << ": " << lat * 1000 << " ms");
  }
  return now - rclcpp::Duration::from_seconds(std::max(lat, 0.0));
}

std::optional<sensor_msgs::msg::CompressedImage> OakDStereoCamera::_encode_jpeg_msg(
  const std::shared_ptr<dai::ImgFrame> & packet, int quality)
{
  std::vector<uchar> encoded;
  bool ok = false;
  try {
    cv::Mat frame = packet->getCvFrame();
    ok = cv::imencode(
      ".jpg", frame, encoded, {static_cast<int>(cv::IMWRITE_JPEG_QUALITY), quality});
  } catch (const cv::Exception & e) {
    RCLCPP_ERROR_STREAM(this->node->get_logger(), "OpenCV JPEG encode error: " << e.what());
    return std::nullopt;
  } catch (const std::runtime_error & e) {
    RCLCPP_ERROR_STREAM(
      this->node->get_logger(), "DepthAI RGB frame conversion error: " << e.what());
    this->_reconnect("rgb frame conversion error");
    return std::nullopt;
  }

  if (!ok) {
    return std::nullopt;
  }

  sensor_msgs::msg::CompressedImage compressed_msg;
  compressed_msg.header.stamp = this->_capture_stamp(packet, "rgb_ext");
  compressed_msg.format = "jpeg";
  // array.array('B') hits rclpy's fast path; plain bytes triggers a
  // per-byte Python range check in the generated setter (very slow).
  // (C++: the bytes are copied straight into the message vector.)
  compressed_msg.data.assign(encoded.begin(), encoded.end());
  return compressed_msg;
}

/**
 * Packet already holds a JPEG from the on-device MJPEG encoder:
 * just wrap the bytes, no decode/encode on the host.
 */
std::optional<sensor_msgs::msg::CompressedImage> OakDStereoCamera::_jpeg_packet_to_msg(
  const std::shared_ptr<dai::ImgFrame> & packet)
{
  sensor_msgs::msg::CompressedImage compressed_msg;
  try {
    const std::vector<std::uint8_t> & data = packet->getData();
    compressed_msg.data.assign(data.begin(), data.end());
  } catch (const std::runtime_error & e) {
    RCLCPP_ERROR_STREAM(this->node->get_logger(), "DepthAI MJPEG packet error: " << e.what());
    this->_reconnect("mjpeg packet error");
    return std::nullopt;
  }
  compressed_msg.header.stamp = this->_capture_stamp(packet, "rgb");
  compressed_msg.format = "jpeg";
  return compressed_msg;
}

/**
 * External low-res feed. The frame is downscaled on the camera, then
 * JPEG-encoded on the host to reduce OAK compute load.
 */
std::pair<size_t, bool> OakDStereoCamera::publish_rgb_external()
{
  if (this->rgb_ext_queue == nullptr) {
    return {0, false};
  }

  std::shared_ptr<dai::ImgFrame> pkt;
  try {
    pkt = this->_latest(this->rgb_ext_queue);
  } catch (const std::runtime_error & e) {
    RCLCPP_ERROR_STREAM(
      this->node->get_logger(), "DepthAI external RGB stream error: " << e.what());
    this->_reconnect("external rgb stream error");
    return {0, false};
  }

  if (pkt == nullptr) {
    return {0, false};
  }

  auto compressed_msg = this->_encode_jpeg_msg(pkt, this->CS_compression_quality);
  if (!compressed_msg.has_value()) {
    RCLCPP_ERROR(this->node->get_logger(), "Failed to JPEG-encode external RGB frame.");
    return {0, false};
  }

  this->cam_pubs->publish(compressed_msg.value());
  return {compressed_msg->data.size(), true};
}

/**
 * Internal full-res feed. Raw frames come from the OAK and are
 * JPEG-encoded on the host to reduce OAK compute load.
 */
void OakDStereoCamera::publish_rgb_internal()
{
  if (this->rgb_queue == nullptr) {
    return;
  }

  std::shared_ptr<dai::ImgFrame> rgb_packet;
  try {
    rgb_packet = this->_latest(this->rgb_queue);
  } catch (const std::runtime_error & e) {
    // X_LINK_ERROR etc.
    RCLCPP_ERROR_STREAM(this->node->get_logger(), "DepthAI RGB stream error: " << e.what());
    this->_reconnect("rgb stream error");
    return;
  }

  if (rgb_packet != nullptr) {
    std::optional<sensor_msgs::msg::CompressedImage> compressed_msg;
    if (this->internal_hw_encode) {
      compressed_msg = this->_jpeg_packet_to_msg(rgb_packet);
    } else {
      compressed_msg = this->_encode_jpeg_msg(rgb_packet, this->internal_quality);
    }
    if (!compressed_msg.has_value()) {
      RCLCPP_ERROR(this->node->get_logger(), "Failed to JPEG-encode internal RGB frame.");
      return;
    }

    this->cam_internal_pubs->publish(compressed_msg.value());
  }
}

sensor_msgs::msg::Image OakDStereoCamera::publish_image(
  const cv::Mat & frame, const std::optional<builtin_interfaces::msg::Time> & stamp)
{
  sensor_msgs::msg::Image msg;
  msg.header.stamp = stamp.has_value() ? stamp.value() :
    static_cast<builtin_interfaces::msg::Time>(this->node->get_clock()->now());
  msg.height = static_cast<uint32_t>(frame.rows);
  msg.width = static_cast<uint32_t>(frame.cols);
  msg.encoding = "16UC1";
  msg.is_bigendian = false;
  msg.step = msg.width * 2;
  const auto * bytes = frame.ptr<uint8_t>(0);
  msg.data.assign(bytes, bytes + frame.total() * frame.elemSize());  // fast path, see _encode_jpeg_msg
  return msg;
}

void OakDStereoCamera::publish_depths()
{
  if (this->depth_queue == nullptr) {
    return;
  }

  std::shared_ptr<dai::ImgFrame> depth_packet;
  try {
    depth_packet = this->_latest(this->depth_queue);
  } catch (const std::runtime_error & e) {
    RCLCPP_ERROR_STREAM(this->node->get_logger(), "DepthAI depth stream error: " << e.what());
    this->_reconnect("depth stream error");
    return;
  }

  if (depth_packet != nullptr) {
    // copy=true: the frame is kept in previous_frames after the packet is released
    cv::Mat depth_frame = depth_packet->getFrame(true);
    if (this->flip_camera) {
      cv::rotate(depth_frame, depth_frame, cv::ROTATE_180);
    }
    if (!depth_frame.isContinuous()) {
      depth_frame = depth_frame.clone();   // np.ascontiguousarray
    }

    // Unused as it's the topic for the raw depth
    // auto msg_depth = this->publish_image(depth_frame);
    // this->depth_pubs->publish(msg_depth);

    // deque(maxlen=number_of_frames_to_average)
    this->previous_frames.push_back(depth_frame);
    while (this->previous_frames.size() > this->previous_frames_maxlen) {
      this->previous_frames.pop_front();
    }
    if (this->previous_frames.empty()) {
      // maxlen = 0: Python's np.mean of an empty deque would raise here.
      return;
    }
    // np.mean(previous_frames, axis=0).round().astype(np.uint16)
    cv::Mat acc = cv::Mat::zeros(depth_frame.size(), CV_64F);
    for (const auto & f : this->previous_frames) {
      cv::Mat f64;
      f.convertTo(f64, CV_64F);
      acc += f64;
    }
    acc /= static_cast<double>(this->previous_frames.size());
    acc.convertTo(this->depth_frame, CV_16U);  // rounds to nearest (half to even, like np.round)

    auto msg_depth_avg = this->publish_image(
      this->depth_frame, this->_capture_stamp(depth_packet, "depth"));
    this->depth_avg_pubs->publish(msg_depth_avg);
  }
}

void OakDStereoCamera::publish_feeds(const std::optional<std::string> & devrule)
{
  this->publish_feeds(devrule, nullptr);
}

void OakDStereoCamera::publish_feeds(
  const std::optional<std::string> & devrule, const std::atomic<bool> * stop_event)
{
  (void)devrule;
  RCLCPP_INFO(this->node->get_logger(), "STARTING TO PUBLISH RGB!!");

  double previous_time = 0;

  int64_t external_c = 0;

  double last_event_time = monotonic();

  {
    std::lock_guard<std::recursive_mutex> lock(this->_dev_lock);
    if (this->device == nullptr) {
      try {
        this->_open_device();
      } catch (const std::exception & e) {
        RCLCPP_ERROR_STREAM(this->node->get_logger(), "Failed to open DepthAI device: " << e.what());
      }
    }
  }

  try {
    while (!this->node->stopped && (stop_event == nullptr || !stop_event->load())) {
      // LATENCY: event-driven instead of a sleep-based timer.
      // getQueueEvents blocks until a frame actually arrives, so the
      // camera drives the loop (no sleep() jitter, no missed frames).
      // The 100 ms timeout keeps the stop flags responsive.
      if (this->device == nullptr) {
        this->_reconnect("device not open");
        last_event_time = monotonic();
        sleep_s(0.1);
        continue;
      }

      std::vector<std::string> events;
      try {
        if (!this->depth_res.has_value()) {
          events = this->device->getQueueEvents(
            std::vector<std::string>{"rgb", "rgb_ext"},
            std::numeric_limits<std::size_t>::max(),
            std::chrono::milliseconds(100));
        } else {
          events = this->device->getQueueEvents(
            std::vector<std::string>{"rgb", "rgb_ext", "depth"},
            std::numeric_limits<std::size_t>::max(),
            std::chrono::milliseconds(100));
        }
      } catch (const std::runtime_error & e) {
        RCLCPP_ERROR_STREAM(this->node->get_logger(), "DepthAI event wait error: " << e.what());
        this->_reconnect("event wait error");
        continue;
      }

      if (!events.empty()) {
        last_event_time = monotonic();
      } else if (monotonic() - last_event_time > this->_watchdog_timeout_s) {
        std::ostringstream reason;
        reason.setf(std::ios::fixed);
        reason.precision(1);
        reason << "no frames for " << this->_watchdog_timeout_s << "s";
        this->_reconnect(reason.str());
        last_event_time = monotonic();
        continue;
      }

      for (const auto & name : events) {
        if (name == "rgb") {
          this->publish_rgb_internal();
        } else if (name == "rgb_ext") {
          // Publish external feed at the requested average FPS.
          // Counter increments per ext frame received (camera fps),
          // publishing fps_external out of every node.fps frames.
          external_c += this->fps_external.at(this->current);
          if (external_c >= this->fps_internal.at(this->current)) {
            auto [bytes_rgb, rgb_packet_state] = this->publish_rgb_external();
            if (rgb_packet_state) {
              double current_time = time_time();
              auto bw = this->node->calculate_bandwidth(
                current_time, previous_time, bytes_rgb);
              previous_time = current_time;
              this->node->cam_bw->publish(bw);
            }
            external_c -= this->fps_internal.at(this->current);
          } else {
            // Drop this ext frame so the topic holds fps_external
            try {
              if (this->rgb_ext_queue != nullptr) {
                this->rgb_ext_queue->tryGetAll();
              }
            } catch (const std::runtime_error &) {
            }
          }
        } else if ((name == "depth" && this->depth_mode) && this->depth_res.has_value()) {
          this->publish_depths();
        }
      }
    }
  } catch (...) {
    // finally:
    this->close_device();
    throw;
  }
  // finally:
  this->close_device();
}

//---------------------------- Pipeline management -------------------
int OakDStereoCamera::_set_current_resolution(const std::string & resolution)
{
  if (resolution == "1080P") {
    return 0;
  } else if (resolution == "4K") {
    return 1;
  } else {
    RCLCPP_ERROR_STREAM(
      this->node->get_logger(), "Unknown resolution " << resolution << ", defaulting to 1080P");
    return 0;
  }
}

/** Rebuild the pipeline with the current resolution settings. */
void OakDStereoCamera::_update_pipeline(const std_msgs::msg::String & rgb_resolution)
{
  this->current = this->_set_current_resolution(rgb_resolution.data);
  RCLCPP_INFO_STREAM(
    this->node->get_logger(),
    "Switching camera resolution to RGB: " << this->rgbResolution_name.at(this->current) <<
      ", Mono: " << this->monoResolution_name.at(this->current));
  this->previous_frames.clear();
  this->previous_frames_maxlen =
    static_cast<size_t>(std::max<int64_t>(0, this->number_of_frames_to_average.at(this->current)));
  this->set_resolution_from_name();
  this->set_resolution();

  this->_build_pipeline();
}

/** Converts string to dai.CameraProperties.SensorResolution */
void OakDStereoCamera::set_resolution_from_name()
{
  const auto & rgb_name = this->rgbResolution_name.at(this->current);
  if (this->RGB_RESOLUTION_MAP.count(rgb_name)) {
    this->rgbResolution = this->RGB_RESOLUTION_MAP.at(rgb_name);
  } else {
    RCLCPP_ERROR_STREAM(
      this->node->get_logger(),
      "RGB Resolution " << rgb_name << " not in the map, using default 1080P");
    this->rgbResolution = dai::ColorCameraProperties::SensorResolution::THE_1080_P;
  }

  const auto & mono_name = this->monoResolution_name.at(this->current);
  if (this->MONO_RESOLUTION_MAP.count(mono_name)) {
    this->monoResolution = this->MONO_RESOLUTION_MAP.at(mono_name);
  } else {
    RCLCPP_ERROR_STREAM(
      this->node->get_logger(),
      "Mono Resolution " << mono_name << " not in the map, using default 480P");
    this->monoResolution = dai::MonoCameraProperties::SensorResolution::THE_480_P;
  }
}

/** Sets the resolution size from the resolution (dai.CameraProperties.SensorResolution) */
void OakDStereoCamera::set_resolution()
{
  if (this->RESOLUTION_MAP_RGB.count(this->rgbResolution)) {
    this->rgb_res = this->RESOLUTION_MAP_RGB.at(this->rgbResolution);
  } else {
    RCLCPP_ERROR(
      this->node->get_logger(),
      "RGB Resolution not in the map");
  }

  if (this->RESOLUTION_MAP_MONO.count(this->monoResolution)) {
    this->depth_res = this->RESOLUTION_MAP_MONO.at(this->monoResolution);
  } else {
    RCLCPP_ERROR(
      this->node->get_logger(),
      "Depth Resolution not in the map");
  }
}


/**
 * (Re)build the entire pipeline graph from scratch using current
 * self.rgbResolution / self.monoResolution / fps settings.
 * Must be called before every open_device(), including on resolution switch.
 */
void OakDStereoCamera::_build_pipeline()
{
  this->pipeline = std::make_shared<dai::Pipeline>();

  // Sources and Outputs
  this->camRgb = this->pipeline->create<dai::node::ColorCamera>();
  if (this->depth_res.has_value()) {
    this->left = this->pipeline->create<dai::node::MonoCamera>();
    this->right = this->pipeline->create<dai::node::MonoCamera>();
    this->stereo = this->pipeline->create<dai::node::StereoDepth>();
  }

  auto rgbOut = this->pipeline->create<dai::node::XLinkOut>();
  auto rgbExtOut = this->pipeline->create<dai::node::XLinkOut>();
  this->queues = {rgbOut, rgbExtOut};

  rgbOut->setStreamName("rgb");
  rgbExtOut->setStreamName("rgb_ext");

  std::shared_ptr<dai::node::XLinkOut> depthOut;
  if (this->depth_res.has_value()) {
    depthOut = this->pipeline->create<dai::node::XLinkOut>();
    depthOut->setStreamName("depth");
    this->queues.push_back(depthOut);
  }

  // LATENCY: device-side XLink queues default to blocking with ~8 frames
  // buffered on the camera. That adds up to ~8 frames of standing delay.
  // Non-blocking + size 1 means old frames are overwritten, so the host
  // always receives the newest frame.
  for (auto & xout : this->queues) {
    xout->input.setBlocking(false);
    xout->input.setQueueSize(1);
  }

  this->pipeline->setXLinkChunkSize(0);  // 0 = unlimited, no chunking, recommended for latency

  //# ---------- Camera parameters ----------
  this->camRgb->setBoardSocket(this->rgbCamSocket);
  this->camRgb->setResolution(this->rgbResolution);
  this->camRgb->setFps(static_cast<float>(this->fps_internal.at(this->current)));
  // Exposure stays auto (ISO/gain included), but the AE is not allowed to
  // buy brightness with a long shutter: past ~4.5 ms the tags smear as soon
  // as the arm moves. Capping the limit makes AE trade time for gain instead.
  this->camRgb->initialControl.setAutoExposureEnable();
  this->camRgb->initialControl.setAutoExposureLimit(
    static_cast<uint32_t>(std::max<int64_t>(1, this->max_exposure_us)));
  this->camRgb->initialControl.setAutoFocusMode(
    dai::CameraControl::AutoFocusMode::CONTINUOUS_PICTURE);
  // Flip is done on-sensor now: frames arrive as JPEG on the host, so we
  // can no longer cv2.rotate them there. This flips both MJPEG streams.
  if (this->flip_camera) {
    this->camRgb->setImageOrientation(
      dai::CameraImageOrientation::ROTATE_180_DEG);
  }
  RCLCPP_INFO_STREAM(
    this->node->get_logger(),
    "RGB camera set to " << to_string(this->rgbResolution) << " at " <<
      this->fps_internal.at(this->current) << " FPS");

  //# Mono Cameras
  if (this->depth_res.has_value()) {
    this->left->setResolution(this->monoResolution.value());
    this->left->setCamera("left");
    this->left->setFps(static_cast<float>(this->fps_depth.at(this->current)));

    this->right->setResolution(this->monoResolution.value());
    this->right->setCamera("right");
    this->right->setFps(static_cast<float>(this->fps_depth.at(this->current)));

    //# Stereo Properties
    this->stereo->setDefaultProfilePreset(
      dai::node::StereoDepth::PresetMode::HIGH_DENSITY);
    // LATENCY: if stereo runs even slightly slower than the mono cameras,
    // its default blocking input queues fill up and every depth frame then
    // waits behind the whole backlog (seconds of standing delay). Keep only
    // the newest L/R pair instead.
    for (auto * stereo_in : {&this->stereo->left, &this->stereo->right}) {
      stereo_in->setBlocking(false);
      stereo_in->setQueueSize(1);
    }

    this->stereo->setDepthAlign(this->rgbCamSocket);

    this->stereo->setOutputSize(
      this->depth_res->first,
      this->depth_res->second);

    this->stereo->setRectification(true);
    this->stereo->setLeftRightCheck(true);
    this->stereo->setExtendedDisparity(this->extended_disparity);   // divides minimum depth by 2
    this->stereo->setSubpixel(this->subpixel);           // incompatible with extended_disparity, better for long range (over 3m) but worse for close objects
  }

  //# Hardware encoders (RVC2 MJPEG block, ~zero host cost)
  // Internal full-res feed: video output (NV12) -> MJPEG @ quality 95
  this->videoEnc = this->pipeline->create<dai::node::VideoEncoder>();
  this->videoEnc->setDefaultProfilePreset(
    static_cast<float>(this->fps_internal.at(this->current)),
    dai::VideoEncoderProperties::Profile::MJPEG);
  this->videoEnc->setQuality(this->internal_quality);
  // LATENCY: small frame pool so the encoder can't hoard frames either.
  this->videoEnc->setNumFramesPool(1);
  // Never let a busy encoder back-pressure the camera (and with it the
  // rgb_ext / manip branch): drop frames instead.
  this->videoEnc->input.setBlocking(false);
  this->videoEnc->input.setQueueSize(1);

  // External low-res feed: downscale on device, JPEG on host
  if (this->ext_from_preview) {
    this->manip = nullptr;
    this->camRgb->setPreviewSize(this->CS_resolution.first, this->CS_resolution.second);
    this->camRgb->setPreviewKeepAspectRatio(true);
    this->camRgb->setInterleaved(false);                // BGR888p, same as the manip output
    this->camRgb->setColorOrder(dai::ColorCameraProperties::ColorOrder::BGR);
  } else {
    this->_build_ext_manip();
  }

  // linking
  if (this->internal_hw_encode) {
    this->camRgb->video.link(this->videoEnc->input);
    this->videoEnc->bitstream.link(rgbOut->input);       // MJPEG -> "rgb"
  } else {
    this->camRgb->video.link(rgbOut->input);             // Raw NV12 -> "rgb"
  }

  if (this->ext_from_preview) {
    this->camRgb->preview.link(rgbExtOut->input);        // ISP-scaled BGR -> "rgb_ext"
  } else {
    this->camRgb->video.link(this->manip->inputImage);
    this->manip->out.link(rgbExtOut->input);             // Raw BGR -> "rgb_ext"
  }

  if (this->depth_res.has_value()) {
    this->left->out.link(this->stereo->left);
    this->right->out.link(this->stereo->right);
    this->stereo->depth.link(depthOut->input);
  }
}

/** Legacy path: resize every full-res frame with ImageManip. */
void OakDStereoCamera::_build_ext_manip()
{
  this->manip = this->pipeline->create<dai::node::ImageManip>();
  this->manip->initialConfig.setResize(
    this->CS_resolution.first, this->CS_resolution.second);
  this->manip->initialConfig.setFrameType(dai::ImgFrame::Type::BGR888p);
  this->manip->setMaxOutputFrameSize(
    this->CS_resolution.first * this->CS_resolution.second * 3);
  // LATENCY: don't let the manip node buffer/backpressure either.
  this->manip->inputImage.setBlocking(false);
  this->manip->inputImage.setQueueSize(1);
}

}  // namespace camera_cpp
