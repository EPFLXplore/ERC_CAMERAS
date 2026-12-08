#include "camera_cpp/cameras/oak1w_stereo_camera.hpp"

#include <algorithm>
#include <iostream>
#include <numeric>
#include <sstream>
#include <string>
#include <vector>

#include "camera_cpp/camera_node.hpp"
#include "camera_cpp/utils.hpp"

namespace camera_cpp
{

static const char * _C_RESET = "\033[0m";
static const char * _C_GREEN = "\033[1;32m";
static const char * _C_RED = "\033[1;31m";
static const char * _C_YELLOW = "\033[1;33m";

static const int _MAX_DEVICE_ATTEMPTS = 10;
static const double _DEVICE_RETRY_DELAY_SEC = 2.0;
static const double _MXID_WAIT_TIMEOUT_SEC = 30.0;
static const double _MXID_WAIT_POLL_SEC = 0.5;
static const double _MXID_WAIT_LOG_INTERVAL_SEC = 5.0;


// Python tries getMxId / getMxid / mxid / deviceId / name because the
// attribute names changed between depthai versions. depthai-core C++ v2
// exposes getMxId().
static std::string _device_mxid(const dai::DeviceInfo & device_info)
{
  return device_info.getMxId();
}


[[maybe_unused]] static std::string _devices_serial_summary()
{
  auto devs = dai::Device::getAllAvailableDevices();
  if (devs.empty()) {
    return "(none)";
  }
  std::ostringstream os;
  for (size_t i = 0; i < devs.size(); ++i) {
    os << (i ? ", " : "") << _device_mxid(devs[i]);
  }
  return os.str();
}


static std::vector<std::string> _mxid_list_from_scan()
{
  std::vector<std::string> out;
  for (const auto & d : dai::Device::getAllAvailableDevices()) {
    out.push_back(_device_mxid(d));
  }
  return out;
}


static bool _wait_until_mxid_in_depthai_scan(
  std::string mxid, const std::string & ros_name, double timeout_sec)
{
  // (mxid or "").strip()
  const auto ws = " \t\n\r\f\v";
  mxid.erase(0, mxid.find_first_not_of(ws));
  mxid.erase(mxid.find_last_not_of(ws) + 1);
  if (mxid.empty()) {
    return true;
  }
  double deadline = monotonic() + timeout_sec;
  double last_log = 0.0;
  while (monotonic() < deadline) {
    auto scan = _mxid_list_from_scan();
    if (std::find(scan.begin(), scan.end(), mxid) != scan.end()) {
      return true;
    }
    double now = monotonic();
    if (now - last_log >= _MXID_WAIT_LOG_INTERVAL_SEC) {
      last_log = now;
      auto vis = _mxid_list_from_scan();
      std::cout << _C_YELLOW << "Oak1W: waiting for MXID " << repr(mxid) << " (node " <<
        repr(ros_name) << ") in DepthAI scan; " << "visible_mxids=" << repr_list(vis) <<
        _C_RESET << std::endl;
    }
    sleep_s(_MXID_WAIT_POLL_SEC);
  }
  return false;
}


Oak1WStereoCamera::Oak1WStereoCamera(CameraNode * node)
{
  this->node = node;
  this->serial = !node->cam_id.empty() ? node->cam_id : "";
  this->ros_name = node->get_name();
  this->device = nullptr;
  this->rgbQueue = nullptr;
  this->last_jpeg_data.clear();
  this->last_open_time = std::nullopt;
  this->last_frame_time = std::nullopt;

  auto devices = dai::Device::getAllAvailableDevices();
  if (!devices.empty()) {
    std::ostringstream devs;
    devs << "[";
    for (size_t i = 0; i < devices.size(); ++i) {
      devs << (i ? ", " : "") << devices[i].toString();
    }
    devs << "]";
    std::cout << _C_GREEN << "Oak1W: DepthAI USB scan — " << devices.size() <<
      " device(s) visible here " <<
      "(MXIDs already opened in another camera node are usually omitted): " << devs.str() <<
      _C_RESET << std::endl;
  } else {
    std::cout << _C_RED << "Oak1W: DepthAI USB scan — no devices found (check USB / power). " <<
      "requested_serial/MXID=" << repr(this->serial) << " ROS node=" << repr(this->ros_name) <<
      _C_RESET << std::endl;
  }

  // self.bridge = CvBridge()  (unused)


  this->node->declare_parameter("info", this->node->default_);
  this->info = this->node->get_parameter("info").as_string();
  this->camera_info_service = this->node->create_service<custom_msg::srv::CameraParams>(
    this->info,
    std::bind(
      &Oak1WStereoCamera::camera_params_callback, this,
      std::placeholders::_1, std::placeholders::_2));

  this->node->declare_parameter("flip_camera", false);
  this->flip_camera = this->node->get_parameter("flip_camera").as_bool();

  // Declared by CameraNode. Too low causes pepper noise; too high motion blur.
  this->max_exposure_us =
    this->node->get_parameter("max_exposure_us").as_int();

  this->pipeline = dai::Pipeline();
  auto cam_rgb = this->pipeline.create<dai::node::ColorCamera>();
  auto enc = this->pipeline.create<dai::node::VideoEncoder>();
  auto rgb_out = this->pipeline.create<dai::node::XLinkOut>();

  rgb_out->setStreamName("rgb");
  cam_rgb->setBoardSocket(dai::CameraBoardSocket::CAM_A);
  cam_rgb->setResolution(dai::ColorCameraProperties::SensorResolution::THE_1080_P);

  int width = static_cast<int>(this->node->get_parameter("x").as_int());
  int height = static_cast<int>(this->node->get_parameter("y").as_int());

  const int NATIVE_W = 1920, NATIVE_H = 1080;  // THE_1080_P sensor resolution

  int g = std::gcd(height, NATIVE_H);
  int scale_num = height / g;
  int scale_den = NATIVE_H / g;
  cam_rgb->setIspScale(scale_num, scale_den);

  int isp_width = (NATIVE_W * scale_num) / scale_den;
  if (width != isp_width) {
    RCLCPP_WARN_STREAM(
      this->node->get_logger(),
      "Requested width=" << width << " does not match the " << NATIVE_W << ":" << NATIVE_H <<
        " aspect ratio at height=" << height << " (expected " << isp_width << "); " <<
        "using " << isp_width << " instead of cropping the frame.");
    width = isp_width;
  }

  cam_rgb->setVideoSize(width, height);
  cam_rgb->setFps(static_cast<float>(this->node->fps));
  cam_rgb->initialControl.setAutoExposureEnable();
  cam_rgb->initialControl.setAutoExposureLimit(
    static_cast<uint32_t>(std::max<int64_t>(1, this->max_exposure_us)));
  cam_rgb->initialControl.setAutoFocusMode(
    dai::CameraControl::AutoFocusMode::CONTINUOUS_PICTURE);

  rgb_out->input.setBlocking(false);
  rgb_out->input.setQueueSize(1);

  enc->setDefaultProfilePreset(
    static_cast<float>(this->node->fps), dai::VideoEncoderProperties::Profile::MJPEG);
  enc->setLossless(false);
  int quality = static_cast<int>(this->node->get_parameter("jpeg_quality").as_int());
  enc->setQuality(quality);
  enc->setNumFramesPool(1);

  cam_rgb->video.link(enc->input);
  enc->bitstream.link(rgb_out->input);
}

void Oak1WStereoCamera::open_device()
{
  std::lock_guard<std::mutex> lock(this->device_lock);
  if (this->device != nullptr && this->rgbQueue != nullptr) {
    return;
  }

  if (!this->serial.empty() &&
    !_wait_until_mxid_in_depthai_scan(this->serial, this->ros_name, _MXID_WAIT_TIMEOUT_SEC))
  {
    std::cout << _C_YELLOW << "Oak1W: MXID " << repr(this->serial) << " still not listed after " <<
      _MXID_WAIT_TIMEOUT_SEC << "s; proceeding anyway " <<
      "(visible_mxids=" << repr_list(_mxid_list_from_scan()) << ")" << _C_RESET << std::endl;
  }

  // open_kw = {"deviceInfo": dai.DeviceInfo(str(self.node.cam_id)), "maxUsbSpeed": dai.UsbSpeed.HIGH}
  const dai::DeviceInfo device_info(this->node->cam_id);
  const dai::UsbSpeed max_usb_speed = dai::UsbSpeed::HIGH;

  for (int attempt = 1; attempt < _MAX_DEVICE_ATTEMPTS + 1; ++attempt) {
    try {
      this->device = std::make_shared<dai::Device>(this->pipeline, device_info, max_usb_speed);
      this->rgbQueue = this->device->getOutputQueue("rgb", 1, false);
      this->last_open_time = monotonic();
      this->last_frame_time = std::nullopt;
      std::cout << _C_GREEN << "Oak1W: opened DepthAI device serial/MXID=" << repr(this->serial) <<
        " ROS node=" << repr(this->ros_name) << "." << _C_RESET << std::endl;
      return;
    } catch (const std::exception & e) {
      this->device = nullptr;
      this->rgbQueue = nullptr;
      if (attempt < _MAX_DEVICE_ATTEMPTS) {
        std::cerr << _C_YELLOW << "Oak1W: open failed serial/MXID=" << repr(this->serial) <<
          " (attempt " << attempt << "/" << _MAX_DEVICE_ATTEMPTS << "): " << e.what() << "; " <<
          "retry in " << _DEVICE_RETRY_DELAY_SEC << "s" << _C_RESET << std::endl;
        sleep_s(_DEVICE_RETRY_DELAY_SEC);
      } else {
        throw;
      }
    }
  }
}

void Oak1WStereoCamera::close_device()
{
  std::lock_guard<std::mutex> lock(this->device_lock);
  this->rgbQueue = nullptr;
  if (this->device != nullptr) {
    try {
      this->device->close();
    } catch (const std::exception &) {
    }
    this->device = nullptr;
  }
  this->last_open_time = std::nullopt;
  this->last_frame_time = std::nullopt;
}

void Oak1WStereoCamera::destroy_ros_entities()
{
  if (this->camera_info_service != nullptr) {
    this->camera_info_service = nullptr;   // destroy_service
  }
}

bool Oak1WStereoCamera::is_open()
{
  std::lock_guard<std::mutex> lock(this->device_lock);
  return this->device != nullptr && this->rgbQueue != nullptr;
}

bool Oak1WStereoCamera::is_healthy(double timeout_sec)
{
  if (!this->is_open()) {
    return false;
  }
  double now = monotonic();
  if (this->last_frame_time.has_value()) {
    return (now - this->last_frame_time.value()) <= timeout_sec;
  }
  if (!this->last_open_time.has_value()) {
    return false;
  }
  return (now - this->last_open_time.value()) <= timeout_sec;
}

void Oak1WStereoCamera::restart_device()
{
  this->close_device();
  this->open_device();
}



void Oak1WStereoCamera::camera_params_callback(
  const std::shared_ptr<custom_msg::srv::CameraParams::Request> request,
  std::shared_ptr<custom_msg::srv::CameraParams::Response> response)
{
  (void)request;
  bool opened_for_calibration = false;
  // finally: (runs on every exit of the try below)
  auto finally = [this, &opened_for_calibration]() {
      if (opened_for_calibration && this->node->stopped) {
        this->close_device();
      }
    };

  std::vector<std::vector<float>> intrinsics;
  std::vector<float> distortion_coefficients;
  try {
    if (!this->is_open()) {
      this->open_device();
      opened_for_calibration = true;
    }
    intrinsics = this->get_intrinsics();
    distortion_coefficients = this->get_coeffs();
  } catch (const std::exception & e) {
    RCLCPP_ERROR_STREAM_THROTTLE(
      this->node->get_logger(), *this->node->get_clock(), 1000,
      "Failed to read camera calibration for MXID=" << repr(this->serial) << ": " << e.what());
    response->fx = response->fy = response->cx = response->cy = 0.0;
    response->distortion_coefficients.clear();
    finally();
    return;
  }
  finally();

  response->fx = static_cast<double>(intrinsics[0][0]);
  response->fy = static_cast<double>(intrinsics[1][1]);
  response->cx = static_cast<double>(intrinsics[0][2]);
  response->cy = static_cast<double>(intrinsics[1][2]);
  response->distortion_coefficients.assign(
    distortion_coefficients.begin(), distortion_coefficients.end());
}

std::vector<std::vector<float>> Oak1WStereoCamera::get_intrinsics()
{
  auto calib_data = this->device->readCalibration();
  return calib_data.getCameraIntrinsics(dai::CameraBoardSocket::RGB, 1280, 720);
}

std::vector<float> Oak1WStereoCamera::get_coeffs()
{
  return this->device->readCalibration().getDistortionCoefficients(dai::CameraBoardSocket::RGB);
}

void Oak1WStereoCamera::publish_feeds(const std::optional<std::string> & devrule)
{
  (void)devrule;
  RCLCPP_INFO(this->node->get_logger(), "STARTING TO PUBLISH FRAMES");
  std::cout << _C_GREEN << "Oak1W: publishing RGB frames (JPEG)." << _C_RESET << std::endl;

  double previous_time = 0.0;
  double reconnect_delay_sec = 1.0;
  double max_reconnect_delay = 10.0;

  while (!this->node->stopped) {
    try {
      if (this->device == nullptr || this->rgbQueue == nullptr) {
        this->open_device();
        reconnect_delay_sec = 1.0;
      }

      auto queue_events = this->device->getQueueEvents(std::vector<std::string>{"rgb"});
      std::shared_ptr<dai::ImgFrame> latest_rgb = nullptr;
      for (const auto & queue_name : queue_events) {
        std::vector<std::shared_ptr<dai::ImgFrame>> packets;
        if (queue_name == "rgb") {
          packets = this->rgbQueue->tryGetAll<dai::ImgFrame>();
        }
        if (!packets.empty()) {
          latest_rgb = packets.back();
        } else {
          sleep_s(0.001);
        }
      }

      if (latest_rgb == nullptr) {
        continue;
      }

      // getData() is already numpy.ndarray[uint8]; hand the publisher an
      // array.array('B') so CompressedImage.data hits its fast path. Passing
      // bytes/numpy instead makes the generated setter validate every byte in
      // pure Python (~100 ms per 1080p frame on the Jetson).
      // (C++: the bytes are copied straight into the message vector.)
      const auto & data = latest_rgb->getData();
      std::vector<uint8_t> jpeg_data(data.begin(), data.end());
      this->last_jpeg_data = jpeg_data;
      this->last_frame_time = monotonic();

      sensor_msgs::msg::CompressedImage msg;
      msg.header.stamp = this->node->get_clock()->now();
      msg.format = "bgr8; jpeg compressed";
      msg.data = std::move(jpeg_data);
      this->node->cam_pubs->publish(msg);

      double current_time = time_time();
      auto bw = this->node->calculate_bandwidth(current_time, previous_time, msg.data.size());
      previous_time = current_time;
      this->node->cam_bw->publish(bw);
    } catch (const std::exception & e) {
      std::ostringstream delay;
      delay.setf(std::ios::fixed);
      delay.precision(1);
      delay << reconnect_delay_sec;
      RCLCPP_ERROR_STREAM_THROTTLE(
        this->node->get_logger(), *this->node->get_clock(), 1000,
        "publish_feeds error, reconnecting in " << delay.str() << "s: " << e.what());
      this->close_device();
      sleep_s(reconnect_delay_sec);
      reconnect_delay_sec = std::min(max_reconnect_delay, reconnect_delay_sec * 2.0);
    }
  }
}

}  // namespace camera_cpp
