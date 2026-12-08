#pragma once

#include <atomic>
#include <memory>
#include <mutex>
#include <string>

#include <rclcpp/rclcpp.hpp>
#include <rclcpp_lifecycle/lifecycle_node.hpp>
#include <sensor_msgs/msg/compressed_image.hpp>
#include <std_msgs/msg/bool.hpp>
#include <std_msgs/msg/float32.hpp>
#include <std_srvs/srv/set_bool.hpp>

#include "camera_cpp/camera_interface.hpp"
#include "camera_cpp/utils.hpp"

namespace camera_cpp
{

/**
 * Create a CameraNode
 */
class CameraNode : public rclcpp_lifecycle::LifecycleNode
{
public:
  using CallbackReturn =
    rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn;

  CameraNode();

  CallbackReturn on_configure(const rclcpp_lifecycle::State & state) override;
  CallbackReturn on_activate(const rclcpp_lifecycle::State & state) override;
  CallbackReturn on_deactivate(const rclcpp_lifecycle::State & state) override;
  CallbackReturn on_cleanup(const rclcpp_lifecycle::State & state) override;
  CallbackReturn on_shutdown(const rclcpp_lifecycle::State & state) override;

  void publish_state(bool is_running);
  void destroy_configured_entities();
  std::unique_ptr<Thread> make_publish_thread();
  bool start_camera();
  void stop_camera();
  void restart_publish_thread_if_needed();
  void health_check_callback();
  void start_cameras_callback(
    const std::shared_ptr<std_srvs::srv::SetBool::Request> request,
    std::shared_ptr<std_srvs::srv::SetBool::Response> response);
  std_msgs::msg::Float32 calculate_bandwidth(
    double current_time, double previous_time, size_t compressed_image_len);

  // Publishers created by a rclpy LifecycleNode with create_publisher() are
  // plain publishers (they publish whatever the lifecycle state is). In
  // rclcpp_lifecycle, create_publisher() returns a LifecyclePublisher that
  // drops messages until it is activated, so the plain rclcpp::Publisher is
  // created explicitly to keep the Python behaviour.
  template<typename MessageT>
  typename rclcpp::Publisher<MessageT>::SharedPtr create_plain_publisher(
    const std::string & topic, const rclcpp::QoS & qos,
    rclcpp::CallbackGroup::SharedPtr callback_group = nullptr)
  {
    rclcpp::PublisherOptions options;
    options.callback_group = callback_group;
    return rclcpp::create_publisher<MessageT>(*this, topic, qos, options);
  }

  // ---- Attributes (public: the camera classes use them through `node`, as in Python)
  rclcpp::CallbackGroup::SharedPtr callback_group;
  std::string default_;   // Python: self.default ("default" is a C++ keyword)
  std::atomic<bool> lifecycle_active{false};
  std::atomic<bool> stopped{true};
  std::unique_ptr<Thread> thread;
  std::shared_ptr<CameraInterface> camera;
  rclcpp::Publisher<sensor_msgs::msg::CompressedImage>::SharedPtr cam_pubs;
  rclcpp::Publisher<std_msgs::msg::Float32>::SharedPtr cam_bw;
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr state;
  rclcpp::Service<std_srvs::srv::SetBool>::SharedPtr service_activation;
  rclcpp::TimerBase::SharedPtr health_timer;
  double health_check_period_sec = 1.0;
  double health_timeout_sec = 3.0;
  std::atomic<bool> _health_reconnect_in_progress{false};
  std::recursive_mutex _camera_operation_lock;

  int64_t max_exposure_us = 0;

  std::string camera_type;
  std::string service_topic;
  std::string publisher_topic;
  std::string publisher_topic_bw;
  std::string devrule;
  std::string state_topic;
  int64_t fps = 10;
  int64_t x = 640;
  int64_t y = 480;
  std::string cam_id;

  // To be used for any camera (set in on_configure)
  rclcpp::QoS qos_profile{rclcpp::KeepLast(1)};
};

}  // namespace camera_cpp
