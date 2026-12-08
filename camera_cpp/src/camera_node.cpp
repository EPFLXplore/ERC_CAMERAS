#include "camera_cpp/camera_node.hpp"

#include <chrono>
#include <exception>
#include <memory>
#include <string>

#include <rclcpp/create_timer.hpp>

#include "camera_cpp/camera_factory.hpp"

namespace camera_cpp
{

CameraNode::CameraNode()
: rclcpp_lifecycle::LifecycleNode("camera_node")
{
  this->callback_group = this->create_callback_group(rclcpp::CallbackGroupType::Reentrant);
  this->default_ = "";
  this->lifecycle_active = false;
  this->stopped = true;
  this->thread = nullptr;
  this->camera = nullptr;
  this->cam_pubs = nullptr;
  this->cam_bw = nullptr;
  this->state = nullptr;
  this->service_activation = nullptr;
  this->health_timer = nullptr;
  this->health_check_period_sec = 1.0;
  this->health_timeout_sec = 3.0;
  this->_health_reconnect_in_progress = false;

  // parameters
  this->declare_parameter("camera_type", this->default_);
  this->declare_parameter("topic_service", this->default_);
  this->declare_parameter("topic_pub", this->default_);
  this->declare_parameter("bw_pub", this->default_);
  this->declare_parameter("devrule", this->default_);
  this->declare_parameter("state", this->default_);
  this->declare_parameter("fps", 10);
  this->declare_parameter("x", 640);
  this->declare_parameter("y", 480);
  this->declare_parameter("max_exposure_us", 4600);
  this->max_exposure_us =
    this->get_parameter("max_exposure_us").get_parameter_value().get<int64_t>();

  // MJPEG encoder quality for DepthAI hardware JPEG (1–100); lower = smaller bandwidth.
  this->declare_parameter("jpeg_quality", 95);
  this->declare_parameter("cam_id", this->default_);
  this->declare_parameter("health_check_period_sec", 1.0);
  this->declare_parameter("health_timeout_sec", 3.0);
}

CameraNode::CallbackReturn CameraNode::on_configure(const rclcpp_lifecycle::State & state)
{
  (void)state;

  this->camera_type = this->get_parameter("camera_type").as_string();
  this->service_topic = this->get_parameter("topic_service").as_string();
  this->publisher_topic = this->get_parameter("topic_pub").as_string();
  this->publisher_topic_bw = this->get_parameter("bw_pub").as_string();
  this->devrule = this->get_parameter("devrule").as_string();
  this->state_topic = this->get_parameter("state").as_string();
  this->fps = this->get_parameter("fps").as_int();
  this->x = this->get_parameter("x").as_int();
  this->y = this->get_parameter("y").as_int();
  this->cam_id = this->get_parameter("cam_id").as_string();
  this->health_check_period_sec = this->get_parameter("health_check_period_sec").as_double();
  this->health_timeout_sec = this->get_parameter("health_timeout_sec").as_double();

  // To be used for any camera
  this->qos_profile = rclcpp::QoS(rclcpp::KeepLast(1))  // KEEP_LAST: only the last n = depth messages are stored in the queue
    .best_effort()     // BEST_EFFORT: message will attempt to send message but if it fails it will not try again
    .durability_volatile();  // VOLATILE: if no subscribers are listening, the message sent is not saved

  // Initialize publishers before creating the camera instance
  this->cam_pubs = this->create_plain_publisher<sensor_msgs::msg::CompressedImage>(
    this->publisher_topic, this->qos_profile, this->callback_group);
  this->cam_bw = this->create_plain_publisher<std_msgs::msg::Float32>(
    this->publisher_topic_bw, rclcpp::QoS(1));
  this->state = this->create_plain_publisher<std_msgs::msg::Bool>(
    this->state_topic, rclcpp::QoS(1));

  try {
    // object camera
    this->camera = CameraFactory::create_camera(this);

    // Service to activate the camera. For now we hardcode the parameters so we use just a SetBool
    this->service_activation = this->create_service<std_srvs::srv::SetBool>(
      this->service_topic,
      std::bind(
        &CameraNode::start_cameras_callback, this,
        std::placeholders::_1, std::placeholders::_2),
      rmw_qos_profile_services_default, this->callback_group);

    this->health_timer = rclcpp::create_timer(
      this->get_node_base_interface(),
      this->get_node_timers_interface(),
      this->get_clock(),
      rclcpp::Duration::from_seconds(this->health_check_period_sec),
      std::bind(&CameraNode::health_check_callback, this),
      this->callback_group);
  } catch (const std::exception & exc) {
    RCLCPP_ERROR_STREAM_THROTTLE(
      this->get_logger(), *this->get_clock(), 5000,
      "Failed to configure camera '" << this->camera_type <<
        "' for lifecycle node: " << exc.what());
    this->camera = nullptr;
    return CallbackReturn::FAILURE;
  }

  RCLCPP_INFO(this->get_logger(), "Cameras ready");
  return CallbackReturn::SUCCESS;
}

CameraNode::CallbackReturn CameraNode::on_activate(const rclcpp_lifecycle::State & state)
{
  (void)state;
  this->lifecycle_active = true;
  this->publish_state(false);
  RCLCPP_INFO(this->get_logger(), "Camera lifecycle node active");
  return CallbackReturn::SUCCESS;
}

CameraNode::CallbackReturn CameraNode::on_deactivate(const rclcpp_lifecycle::State & state)
{
  (void)state;
  this->lifecycle_active = false;
  this->stop_camera();
  RCLCPP_INFO(this->get_logger(), "Camera lifecycle node inactive");
  return CallbackReturn::SUCCESS;
}

CameraNode::CallbackReturn CameraNode::on_cleanup(const rclcpp_lifecycle::State & state)
{
  (void)state;
  this->lifecycle_active = false;
  this->stop_camera();
  this->destroy_configured_entities();
  this->camera = nullptr;
  this->thread = nullptr;
  RCLCPP_INFO(this->get_logger(), "Camera lifecycle node cleaned up");
  return CallbackReturn::SUCCESS;
}

CameraNode::CallbackReturn CameraNode::on_shutdown(const rclcpp_lifecycle::State & state)
{
  (void)state;
  this->lifecycle_active = false;
  this->stop_camera();
  this->destroy_configured_entities();
  return CallbackReturn::SUCCESS;
}

void CameraNode::publish_state(bool is_running)
{
  if (this->state == nullptr) {
    return;
  }
  std_msgs::msg::Bool msg;
  msg.data = is_running;
  this->state->publish(msg);
}

void CameraNode::destroy_configured_entities()
{
  if (this->health_timer != nullptr) {
    this->health_timer->cancel();
    this->health_timer = nullptr;   // destroy_timer
  }

  if (this->service_activation != nullptr) {
    this->service_activation = nullptr;   // destroy_service
  }

  if (this->camera != nullptr && this->camera->has_destroy_ros_entities()) {
    this->camera->destroy_ros_entities();
  }

  if (this->cam_pubs != nullptr) {
    this->cam_pubs = nullptr;   // destroy_publisher
  }
  if (this->cam_bw != nullptr) {
    this->cam_bw = nullptr;
  }
  if (this->state != nullptr) {
    this->state = nullptr;
  }
}

std::unique_ptr<Thread> CameraNode::make_publish_thread()
{
  auto camera = this->camera;
  auto devrule = this->devrule;
  if (this->camera_type == "oakd_stereo") {
    return std::make_unique<Thread>([camera]() {camera->publish_feeds();});
  }
  if (this->camera_type == "realsense_stereo") {
    return std::make_unique<Thread>([camera, devrule]() {camera->publish_feeds(devrule);});
  }
  if (this->camera_type == "oak1w_stereo") {
    return std::make_unique<Thread>([camera]() {camera->publish_feeds();});
  }
  return std::make_unique<Thread>([camera, devrule]() {camera->publish_feeds(devrule);});
}

bool CameraNode::start_camera()
{
  std::lock_guard<std::recursive_mutex> lock(this->_camera_operation_lock);
  if (this->camera == nullptr) {
    throw std::runtime_error("Camera is not configured");
  }

  this->stopped = false;
  if (this->thread != nullptr && this->thread->is_alive()) {
    if (this->camera_type == "oakd_stereo") {  // If already running HDS needs to answer to be true for the tasks
      RCLCPP_WARN(this->get_logger(), "Camera is already running");
      return true;
    }
    return false;
  }

  if (this->camera->has_open_device()) {
    this->camera->open_device();
  }

  this->thread = this->make_publish_thread();
  this->thread->start();
  this->publish_state(true);
  return true;
}

void CameraNode::stop_camera()
{
  std::lock_guard<std::recursive_mutex> lock(this->_camera_operation_lock);
  this->stopped = true;
  if (this->thread != nullptr && this->thread->is_alive()) {
    this->thread->join(2.0);
  }
  if (this->camera != nullptr && this->camera->has_close_device()) {
    this->camera->close_device();
  }
  this->publish_state(false);
}

void CameraNode::restart_publish_thread_if_needed()
{
  if (this->stopped || this->camera == nullptr) {
    return;
  }
  if (this->thread != nullptr && this->thread->is_alive()) {
    return;
  }
  RCLCPP_WARN(this->get_logger(), "Camera publish thread died, restarting it");
  this->thread = this->make_publish_thread();
  this->thread->start();
}

void CameraNode::health_check_callback()
{
  if (!this->lifecycle_active || this->stopped || this->camera == nullptr) {
    return;
  }
  if (this->_health_reconnect_in_progress) {
    return;
  }
  std::unique_lock<std::recursive_mutex> lock(this->_camera_operation_lock, std::try_to_lock);
  if (!lock.owns_lock()) {
    return;
  }

  try {
    bool thread_alive = this->thread != nullptr && this->thread->is_alive();
    if (!thread_alive) {
      this->restart_publish_thread_if_needed();
      // Give the restarted publisher one health window to reopen hardware
      // and deliver frames before declaring it unhealthy again.
      this->_health_reconnect_in_progress = false;
      return;
    }

    bool is_healthy = true;
    if (this->camera->has_is_healthy()) {
      is_healthy = this->camera->is_healthy(this->health_timeout_sec);
    } else if (this->camera->has_is_open()) {
      is_healthy = this->camera->is_open();
    }

    if (is_healthy) {
      this->publish_state(true);
      this->_health_reconnect_in_progress = false;
      return;
    }

    this->_health_reconnect_in_progress = true;
    this->publish_state(false);
    RCLCPP_WARN(this->get_logger(), "Camera health check failed, reconnecting device");
    // The publish thread already has the reconnect loop. Closing the
    // device here forces its next iteration to reopen the same MXID.
    if (this->camera->has_close_device()) {
      this->camera->close_device();
    }
  } catch (const std::exception & e) {
    RCLCPP_ERROR_STREAM(this->get_logger(), "Camera health reconnect failed: " << e.what());
  }
  // finally:
  this->_health_reconnect_in_progress = false;
  // the lock is released when `lock` goes out of scope
}

void CameraNode::start_cameras_callback(
  const std::shared_ptr<std_srvs::srv::SetBool::Request> request,
  std::shared_ptr<std_srvs::srv::SetBool::Response> response)
{
  if (!this->lifecycle_active) {
    response->success = false;
    response->message = "Camera lifecycle node is not active";
    return;
  }

  if (request->data) {
    bool started = false;
    try {
      started = this->start_camera();
    } catch (const std::exception & e) {
      this->stopped = true;
      this->publish_state(false);
      response->success = false;
      response->message = std::string("Failed to open camera device: ") + e.what();
      return;
    }

    if (!started) {
      response->success = false;
      response->message = "Cameras are already running";
      return;
    }

    response->success = true;
    response->message = "Cameras started";
  } else {
    bool had_thread = this->thread != nullptr && this->thread->is_alive();
    this->stop_camera();
    response->success = had_thread;
    response->message = had_thread ? "Cameras stopped" : "No camera thread to stop";
  }
}

std_msgs::msg::Float32 CameraNode::calculate_bandwidth(
  double current_time, double previous_time, size_t compressed_image_len)
{
  double elapsed_time = current_time - previous_time;
  std_msgs::msg::Float32 bw;
  bw.data = static_cast<float>(
    static_cast<double>(compressed_image_len * 8) / (elapsed_time * 1'000'000));  // Bandwidth in Mbps

  return bw;
}

}  // namespace camera_cpp

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto cameras_publisher = std::make_shared<camera_cpp::CameraNode>();
  rclcpp::executors::MultiThreadedExecutor executor;
  executor.add_node(cameras_publisher->get_node_base_interface());

  try {
    executor.spin();
  } catch (const std::exception &) {
  }
  // finally:
  cameras_publisher->stop_camera();
  executor.remove_node(cameras_publisher->get_node_base_interface());
  cameras_publisher.reset();   // destroy_node
  rclcpp::shutdown();
  return 0;
}
