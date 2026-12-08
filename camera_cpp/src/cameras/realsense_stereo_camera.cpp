#include "camera_cpp/cameras/realsense_stereo_camera.hpp"

#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include "camera_cpp/camera_node.hpp"
#include "camera_cpp/utils.hpp"

namespace camera_cpp
{

// np.asanyarray(frame.get_data()): wrap a RealSense video frame in a cv::Mat
// (copied, so it outlives the frame).
static cv::Mat to_mat(const rs2::video_frame & frame)
{
  int type = CV_8UC1;
  switch (frame.get_bytes_per_pixel()) {
    case 1: type = CV_8UC1; break;
    case 2: type = CV_16UC1; break;
    case 3: type = CV_8UC3; break;
    case 4: type = CV_8UC4; break;
    default: break;
  }
  return cv::Mat(
    frame.get_height(), frame.get_width(), type,
    const_cast<void *>(frame.get_data()), frame.get_stride_in_bytes()).clone();
}

RealSenseStereoCamera::RealSenseStereoCamera(CameraNode * node)
{
  this->node = node;

  this->serial_number = this->node->devrule;
  this->node->declare_parameter("info", this->node->default_);
  this->info = this->node->get_parameter("info").as_string();
  this->node->declare_parameter("depth_req", this->node->default_);
  this->depth_request = this->node->get_parameter("depth_req").as_string();

  // Service to retrieve the parameters of the camera
  this->camera_info_service = this->node->create_service<custom_msg::srv::CameraParams>(
    this->info + this->serial_number,
    std::bind(
      &RealSenseStereoCamera::camera_params_callback, this,
      std::placeholders::_1, std::placeholders::_2));
  this->profile = std::nullopt;
  this->pipe = rs2::pipeline();
  this->config = rs2::config();

  this->context = rs2::context();
  this->devices = this->context.query_devices();

  // Publisher for RGBD + service to activate the depth mode
  this->color_depth_pub = this->node->create_plain_publisher<custom_msg::msg::CompressedRGBD>(
    this->node->publisher_topic + "_plus_depth", rclcpp::QoS(1));
  this->depth_change = this->node->create_service<std_srvs::srv::SetBool>(
    this->depth_request,
    std::bind(
      &RealSenseStereoCamera::depth_callback, this,
      std::placeholders::_1, std::placeholders::_2));
  this->depth_mode = false;

  //# -----------------------------------------------------
  //# Check that the camera is found with the serial number
  if (this->devices.size() == 0) {
    RCLCPP_ERROR(this->node->get_logger(), "No RealSense devices found!");
    throw std::runtime_error("No RealSense devices found!");
  }

  bool desired_found = false;
  for (auto && cam : this->devices) {
    RCLCPP_INFO_STREAM(
      this->node->get_logger(),
      "Found device : " << cam.get_info(RS2_CAMERA_INFO_NAME) << ", with serial nbr: " <<
        cam.get_info(RS2_CAMERA_INFO_SERIAL_NUMBER));
    if (std::string(cam.get_info(RS2_CAMERA_INFO_SERIAL_NUMBER)) == this->serial_number) {
      desired_found = true;
    }
  }

  // self.bridge = CvBridge() -> cv2_to_compressed_imgmsg() in utils.hpp
  this->config.enable_device(this->serial_number);
  if (desired_found) {
    RCLCPP_INFO_STREAM(
      this->node->get_logger(), "Enabled Realsense Camera with serial : " << this->serial_number);
  } else {
    RCLCPP_INFO_STREAM(
      this->node->get_logger(),
      "Could NOT enable Realsense Camera with serial : " << this->serial_number);
  }
  //# -----------------------------------------------------------

  RCLCPP_INFO_STREAM(
    this->node->get_logger(),
    "Started CameraParams service at: " << this->info + this->serial_number);
}

// Depth mode: 0 => Off, 1 => On
void RealSenseStereoCamera::depth_callback(
  const std::shared_ptr<std_srvs::srv::SetBool::Request> request,
  std::shared_ptr<std_srvs::srv::SetBool::Response> response)
{
  this->depth_mode = request->data;
  response->success = true;
}


std::optional<float> RealSenseStereoCamera::get_depth_scale()
{
  if (this->profile.has_value()) {
    float depth_scale =
      this->profile->get_device().first<rs2::depth_sensor>().get_depth_scale();
    return depth_scale;
  }
  return std::nullopt;
}

// A method to get the intrinsic camera matrix.
std::optional<std::map<std::string, float>> RealSenseStereoCamera::get_intrinsics()
{
  if (!this->profile.has_value()) {
    RCLCPP_WARN(this->node->get_logger(), "CameraParams requested before pipeline was started.");
    return std::nullopt;
  } else {
    rs2_intrinsics intrinsics =
      this->profile->get_stream(RS2_STREAM_COLOR)
      .as<rs2::video_stream_profile>()
      .get_intrinsics();
    std::map<std::string, float> out = {
      {"fx", intrinsics.fx},
      {"fy", intrinsics.fy},
      {"cx", intrinsics.ppx},
      {"cy", intrinsics.ppy},
    };
    return out;
  }
}

// A method to get the distortion coefficients.
std::vector<float> RealSenseStereoCamera::get_coeffs()
{
  rs2_intrinsics intrinsics{};
  if (this->profile.has_value()) {
    intrinsics =
      this->profile->get_stream(RS2_STREAM_COLOR)
      .as<rs2::video_stream_profile>()
      .get_intrinsics();
  }

  // Extract the distortion coefficients from the intrinsics object.
  return std::vector<float>(std::begin(intrinsics.coeffs), std::end(intrinsics.coeffs));
}


// A method to get the depth data from the RealSense camera.
cv::Mat RealSenseStereoCamera::get_depth()
{
  rs2::frameset frameset =
    this->pipe.wait_for_frames();  // Wait for the next set of frames from the pipeline.
  rs2::frameset aligned_frame = this->align->process(frameset);  // TODO added
  rs2::depth_frame depth_frame =
    aligned_frame.get_depth_frame();

  cv::Mat depth =
    to_mat(depth_frame);  // Convert the depth frame to a NumPy array.

  return depth;
}

void RealSenseStereoCamera::camera_params_callback(
  const std::shared_ptr<custom_msg::srv::CameraParams::Request> request,
  std::shared_ptr<custom_msg::srv::CameraParams::Response> response)
{
  (void)request;
  if (this->profile.has_value()) {
    auto intrinsics = this->get_intrinsics();
    auto depth_scale = this->get_depth_scale();
    auto distortion_coefficients = this->get_coeffs();
    response->depth_scale = depth_scale.value_or(0.0f);
    response->fx = static_cast<double>(intrinsics->at("fx"));
    response->fy = static_cast<double>(intrinsics->at("fy"));
    response->cx = static_cast<double>(intrinsics->at("cx"));
    response->cy = static_cast<double>(intrinsics->at("cy"));
    response->distortion_coefficients.assign(
      distortion_coefficients.begin(), distortion_coefficients.end());
  }
}

// A method to get the color image from the RealSense camera.
cv::Mat RealSenseStereoCamera::get_image()
{
  rs2::frameset frameset = this->pipe.wait_for_frames();

  rs2::video_frame color_frame =
    frameset.get_color_frame();  // Get the color frame from the frameset.

  cv::Mat color =
    to_mat(color_frame);  // Convert the color frame to a NumPy array.

  return color;
}

std::pair<cv::Mat, cv::Mat> RealSenseStereoCamera::get_rgbd(
  rs2::spatial_filter & spatial, rs2::temporal_filter & temporal,
  rs2::hole_filling_filter & hole_filling)
{
  rs2::frameset frameset = this->pipe.wait_for_frames();
  cv::Mat color_frame = to_mat(frameset.get_color_frame());
  rs2::frame depth_frame = frameset.get_depth_frame();

  // Apply filters in this order
  rs2::frame filtered = spatial.process(depth_frame);
  filtered = temporal.process(filtered);
  filtered = hole_filling.process(filtered);

  cv::Mat depth = to_mat(filtered.as<rs2::video_frame>());

  return {color_frame, depth};
}

cv::Mat RealSenseStereoCamera::get_rgb()
{
  try {
    // frameset = this->pipe.wait_for_frames();
    rs2::frameset frameset;
    this->pipe.poll_for_frames(&frameset);
    cv::Mat color;
    rs2::video_frame color_frame = frameset ? frameset.get_color_frame() : rs2::video_frame(rs2::frame());
    if (!color_frame) {
      // raise RuntimeError("No color frame received")
      sleep_s(0.001);
    } else {
      color = to_mat(color_frame);
    }
    return color;
  } catch (const rs2::error & e) {
    RCLCPP_ERROR_STREAM(this->node->get_logger(), "Error getting RGB frame: " << e.what());
    return cv::Mat();
  }
}

cv::Mat RealSenseStereoCamera::get_baw()
{
  rs2::frameset frameset;
  this->pipe.poll_for_frames(&frameset);
  rs2::video_frame gray_frame = frameset ? frameset.get_color_frame() : rs2::video_frame(rs2::frame());  // configured to Y8
  if (!gray_frame) {
    sleep_s(0.001);
    return cv::Mat();
  }
  return to_mat(gray_frame);
}


void RealSenseStereoCamera::publish_feeds(const std::optional<std::string> & camera_id)
{
  (void)camera_id;

  RCLCPP_INFO(this->node->get_logger(), "STARTING TO PUBLISH RGB");

  std::optional<rs2::spatial_filter> spatial;
  std::optional<rs2::temporal_filter> temporal;
  std::optional<rs2::hole_filling_filter> hole_filling;

  try {
    // this->config.enable_stream(RS2_STREAM_COLOR, x, y, RS2_FORMAT_BGR8, fps);

    this->config.enable_stream(
      RS2_STREAM_COLOR, static_cast<int>(this->node->x), static_cast<int>(this->node->y),
      RS2_FORMAT_Y8, static_cast<int>(this->node->fps));

    if (this->depth_mode == true) {
      this->config.enable_stream(
        RS2_STREAM_DEPTH, static_cast<int>(this->node->x), static_cast<int>(this->node->y),
        RS2_FORMAT_Z16, static_cast<int>(this->node->fps));

      spatial.emplace();
      temporal.emplace();
      hole_filling.emplace();
      this->align = std::make_shared<rs2::align>(RS2_STREAM_DEPTH);
    }

    this->profile = this->pipe.start(this->config);
    RCLCPP_INFO(this->node->get_logger(), "Pipeline started successfully.");


    // sensor = this->pipe.get_active_profile().get_device().query_sensors()[0]

    // Set the exposure anytime during the operation
    // For the image to be darker
    // sensor.set_option(RS2_OPTION_EXPOSURE, 8000)

    // spatial.set_option(RS2_OPTION_FILTER_MAGNITUDE, 2)
    // spatial.set_option(RS2_OPTION_FILTER_SMOOTH_ALPHA, 0.5)
    // spatial.set_option(RS2_OPTION_FILTER_SMOOTH_DELTA, 20)

    // temporal.set_option(RS2_OPTION_FILTER_SMOOTH_ALPHA, 0.4)
    // temporal.set_option(RS2_OPTION_FILTER_SMOOTH_DELTA, 20)
  } catch (const std::exception & e) {
    RCLCPP_ERROR_STREAM(
      this->node->get_logger(), "Failed to start RealSense pipeline: " << e.what());
    return;
  }

  double previous_time = 0;
  sensor_msgs::msg::CompressedImage compressed_image;
  double prev_rgb_time = time_time();

  while (!this->node->stopped) {
    double rgb_time = time_time();

    if (this->depth_mode == false) {
      // frame = this->get_rgb();
      cv::Mat frame = this->get_baw();
      if (frame.empty()) {
        continue;
      }

      if (rgb_time - prev_rgb_time >= 1.0 / static_cast<double>(this->node->fps)) {
        compressed_image = cv2_to_compressed_imgmsg(frame, "jpeg");
        compressed_image.header.stamp = this->node->get_clock()->now();
        this->node->cam_pubs->publish(compressed_image);

        double current_time = time_time();
        auto bw = this->node->calculate_bandwidth(
          current_time, previous_time, compressed_image.data.size());
        previous_time = current_time;
        this->node->cam_bw->publish(bw);

        prev_rgb_time = time_time();
      }

      // else:
      //     RCLCPP_ERROR(this->node->get_logger(), "AAAAAhhhhh");
    } else {
      // .value(): like the Python code, the filters only exist when depth
      // mode was on when the pipeline started.
      auto [frame_color, frame_depth] = this->get_rgbd(
        spatial.value(), temporal.value(), hole_filling.value());

      compressed_image = cv2_to_compressed_imgmsg(frame_color);
      compressed_image.header.stamp = this->node->get_clock()->now();
      this->node->cam_pubs->publish(compressed_image);

      sensor_msgs::msg::Image msg;
      msg.header.stamp = this->node->get_clock()->now();
      msg.height = static_cast<uint32_t>(frame_depth.rows);
      msg.width = static_cast<uint32_t>(frame_depth.cols);
      msg.encoding = "mono16";  // Encoding for uint16 depth images
      msg.is_bigendian = false;
      msg.step = msg.width * 2;  // 2 bytes per pixel
      const auto * bytes = frame_depth.ptr<uint8_t>(0);
      msg.data.assign(bytes, bytes + frame_depth.total() * frame_depth.elemSize());

      custom_msg::msg::CompressedRGBD full_msg;
      full_msg.color = compressed_image;
      full_msg.depth = msg;
      this->color_depth_pub->publish(full_msg);

      double current_time = time_time();
      auto bw = this->node->calculate_bandwidth(
        current_time, previous_time, compressed_image.data.size() + msg.data.size());
      previous_time = current_time;
      this->node->cam_bw->publish(bw);
    }

    sleep_s(0.001);
  }

  this->pipe.stop();
}

}  // namespace camera_cpp
