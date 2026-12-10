#include <cstring>
#include <map>
#include <memory>
#include <mutex>
#include <sstream>
#include <string>
#include <thread>
#include <vector>

#include <gst/gst.h>

#include <rcl_interfaces/msg/set_parameters_result.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/compressed_image.hpp>

// Gst.init(None) is done at the start of main() (Python does it at import).

// this node subscribes to ROS2 CompressedImage topics inside the rover, and creates independant
// Gstreamer feeds

struct CameraEntry
{
  std::string topic;
  int port;
};

static const std::vector<CameraEntry> _NAV_CAMERAS = {
  {"/CS/feed_camera_nav_0", 5000},
  {"/CS/feed_camera_nav_1", 5002},
  {"/CS/feed_camera_nav_2", 5004},
  {"/CS/feed_camera_nav_3", 5006},
};

static const std::vector<CameraEntry> _CS_CAMERAS = {
  {"/ROVER/feed_camera_cs_top", 5008},
  {"/ROVER/feed_camera_cs_right_steer", 5010},
  {"/ROVER/feed_camera_cs_left_steer", 5012},
  // Microscrope is 5014
  {"/ROVER/feed_camera_cs_drill_inside", 5016},
};

static const std::vector<CameraEntry> _HD_CAMERAS = {
  {"/ROVER/feed_camera_hd_0", 5018}};

static const int CAM_FPS = 15;
static const int CAM_BITRATE_KBPS = 800;

class CameraStream
{
public:
  CameraStream(
    int index, const std::string & topic, const std::string & host, int port,
    int width, int height, int fps, int bitrate, rclcpp::Logger logger)
  : topic(topic), _logger(logger)
  {
    this->_pts = 0;
    this->_duration = GST_SECOND / static_cast<guint64>(fps);

    std::ostringstream pipeline_str;
    pipeline_str <<
      "appsrc name=src" << index << " " <<
      "is-live=true format=time block=false " <<
      "max-buffers=1 leaky-type=downstream " <<
      "caps=\"image/jpeg,framerate=" << fps << "/1\" " <<
      "! queue max-size-buffers=1 max-size-bytes=0 max-size-time=0 leaky=downstream " <<
      "! jpegdec " <<
      "! videoconvert " <<
      "! videoscale " <<
      "! video/x-raw,format=I420,width=" << width << ",height=" << height << ",framerate=" <<
      fps << "/1 " <<
      "! x264enc name=enc" << index << " bitrate=" << bitrate <<
      " tune=zerolatency speed-preset=superfast " <<
      "key-int-max=" << fps << " vbv-buf-capacity=1000 " <<
      "! h264parse " <<
      "! rtph264pay pt=96 config-interval=1 mtu=1200 " <<
      "! udpsink host=" << host << " port=" << port << " sync=false async=false buffer-size=65536";

    GError * error = nullptr;
    this->_pipeline = gst_parse_launch(pipeline_str.str().c_str(), &error);
    if (error != nullptr) {
      std::string message = error->message;
      g_error_free(error);
      if (this->_pipeline == nullptr) {
        throw std::runtime_error("gst_parse_launch: " + message);
      }
    }
    this->_appsrc = gst_bin_get_by_name(
      GST_BIN(this->_pipeline), ("src" + std::to_string(index)).c_str());
    this->_encoder = gst_bin_get_by_name(
      GST_BIN(this->_pipeline), ("enc" + std::to_string(index)).c_str());

    GstBus * bus = gst_element_get_bus(this->_pipeline);
    gst_bus_add_signal_watch(bus);
    g_signal_connect(bus, "message::error", G_CALLBACK(&CameraStream::_on_error), this);
    g_signal_connect(bus, "message::warning", G_CALLBACK(&CameraStream::_on_warning), this);
    gst_object_unref(bus);

    gst_element_set_state(this->_pipeline, GST_STATE_PLAYING);
    RCLCPP_INFO_STREAM(logger, "[GstBridge] " << topic << " → " << host << ":" << port);
  }

  ~CameraStream()
  {
    if (this->_appsrc) {gst_object_unref(this->_appsrc);}
    if (this->_encoder) {gst_object_unref(this->_encoder);}
    if (this->_pipeline) {gst_object_unref(this->_pipeline);}
  }

  static void _on_error(GstBus * bus, GstMessage * msg, gpointer user_data)
  {
    (void)bus;
    auto * self = static_cast<CameraStream *>(user_data);
    GError * err = nullptr;
    gchar * dbg = nullptr;
    gst_message_parse_error(msg, &err, &dbg);
    RCLCPP_ERROR_STREAM(
      self->_logger, "[GstBridge] " << self->topic << " ERROR: " <<
        (err ? err->message : "") << " | " << (dbg ? dbg : "None"));
    if (err) {g_error_free(err);}
    g_free(dbg);
  }

  static void _on_warning(GstBus * bus, GstMessage * msg, gpointer user_data)
  {
    (void)bus;
    auto * self = static_cast<CameraStream *>(user_data);
    GError * warn = nullptr;
    gchar * dbg = nullptr;
    gst_message_parse_warning(msg, &warn, &dbg);
    RCLCPP_WARN_STREAM(
      self->_logger, "[GstBridge] " << self->topic << " WARNING: " <<
        (warn ? warn->message : "") << " | " << (dbg ? dbg : "None"));
    if (warn) {g_error_free(warn);}
    g_free(dbg);
  }

  void push(const std::vector<uint8_t> & jpeg_bytes)
  {
    GstBuffer * buf = gst_buffer_new_allocate(nullptr, jpeg_bytes.size(), nullptr);
    gst_buffer_fill(buf, 0, jpeg_bytes.data(), jpeg_bytes.size());
    {
      std::lock_guard<std::mutex> lock(this->_lock);
      GST_BUFFER_PTS(buf) = this->_pts;
      GST_BUFFER_DURATION(buf) = this->_duration;
      this->_pts += this->_duration;
    }
    GstFlowReturn ret = GST_FLOW_OK;
    g_signal_emit_by_name(this->_appsrc, "push-buffer", buf, &ret);
    gst_buffer_unref(buf);   // push-buffer (the signal) does not take ownership
    if (ret != GST_FLOW_OK) {
      RCLCPP_WARN_STREAM(
        this->_logger, "[GstBridge] " << this->topic << " push-buffer returned " <<
          gst_flow_get_name(ret));
    }
  }

  void set_bitrate(int kbps)
  {
    g_object_set(G_OBJECT(this->_encoder), "bitrate", static_cast<guint>(kbps), nullptr);
  }

  void stop()
  {
    GstFlowReturn ret;
    g_signal_emit_by_name(this->_appsrc, "end-of-stream", &ret);
    gst_element_set_state(this->_pipeline, GST_STATE_NULL);
  }

  std::string topic;

private:
  rclcpp::Logger _logger;
  std::mutex _lock;
  guint64 _pts = 0;
  guint64 _duration = 0;
  GstElement * _pipeline = nullptr;
  GstElement * _appsrc = nullptr;
  GstElement * _encoder = nullptr;
};


class GstCameraBridgeNode : public rclcpp::Node
{
public:
  GstCameraBridgeNode()
  : rclcpp::Node("gst_camera_bridge")
  {
    this->declare_parameter("mode", std::string("nav"));  // "nav" or "cs" or "hd"
    this->declare_parameter("host", std::string("169.254.55.166"));  // .166 Control Station NUC
    this->declare_parameter("base_port", 5000);
    this->declare_parameter("width", 428);
    this->declare_parameter("height", 240);
    this->declare_parameter("fps", CAM_FPS);
    this->declare_parameter("bitrate", CAM_BITRATE_KBPS);

    std::string mode = this->get_parameter("mode").as_string();
    std::string host = this->get_parameter("host").as_string();
    int width = static_cast<int>(this->get_parameter("width").as_int());
    int height = static_cast<int>(this->get_parameter("height").as_int());
    int fps = static_cast<int>(this->get_parameter("fps").as_int());
    int bitrate = static_cast<int>(this->get_parameter("bitrate").as_int());

    const std::vector<CameraEntry> * camera_list;
    if (mode == "hd") {
      camera_list = &_HD_CAMERAS;
    } else if (mode == "cs") {
      camera_list = &_CS_CAMERAS;
    } else {
      camera_list = &_NAV_CAMERAS;
    }

    auto qos = rclcpp::QoS(rclcpp::KeepLast(1))
      .best_effort()
      .durability(rclcpp::DurabilityPolicy::SystemDefault);

    GMainLoop * loop = g_main_loop_new(nullptr, FALSE);
    std::thread([loop]() {g_main_loop_run(loop);}).detach();

    for (size_t i = 0; i < camera_list->size(); ++i) {
      const auto & cam = (*camera_list)[i];
      const std::string topic = cam.topic;
      int port = cam.port;
      this->_streams[topic] = std::make_unique<CameraStream>(
        static_cast<int>(i), topic, host, port, width, height, fps, bitrate, this->get_logger());
      this->_subscriptions.push_back(
        this->create_subscription<sensor_msgs::msg::CompressedImage>(
          topic, qos,
          [this, topic](const sensor_msgs::msg::CompressedImage::SharedPtr msg) {
            this->_streams[topic]->push(msg->data);
          }));
    }

    this->_param_cb_handle = this->add_on_set_parameters_callback(
      std::bind(&GstCameraBridgeNode::_on_set_parameters, this, std::placeholders::_1));
  }

  rcl_interfaces::msg::SetParametersResult _on_set_parameters(
    const std::vector<rclcpp::Parameter> & params)
  {
    for (const auto & p : params) {
      if (p.get_name() == "bitrate" && p.get_type() == rclcpp::ParameterType::PARAMETER_INTEGER) {
        for (auto & [topic, s] : this->_streams) {
          (void)topic;
          s->set_bitrate(static_cast<int>(p.as_int()));
        }
        RCLCPP_INFO_STREAM(
          this->get_logger(), "[GstBridge] bitrate updated to " << p.as_int() << " kbps");
      }
    }
    rcl_interfaces::msg::SetParametersResult result;
    result.successful = true;
    return result;
  }

  void destroy_node()
  {
    for (auto & [topic, s] : this->_streams) {
      (void)topic;
      s->stop();
    }
  }

private:
  std::map<std::string, std::unique_ptr<CameraStream>> _streams;
  std::vector<rclcpp::Subscription<sensor_msgs::msg::CompressedImage>::SharedPtr> _subscriptions;
  rclcpp::node_interfaces::OnSetParametersCallbackHandle::SharedPtr _param_cb_handle;
};


int main(int argc, char ** argv)
{
  gst_init(nullptr, nullptr);
  rclcpp::init(argc, argv);
  auto node = std::make_shared<GstCameraBridgeNode>();
  try {
    rclcpp::spin(node);
  } catch (const std::exception &) {
  }
  // finally:
  node->destroy_node();
  node.reset();
  rclcpp::shutdown();
  return 0;
}
