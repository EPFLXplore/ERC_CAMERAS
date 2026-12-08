#include <iostream>
#include <memory>
#include <sstream>
#include <string>
#include <thread>
#include <vector>

#include <depthai/depthai.hpp>
#include <gst/gst.h>

// Gst.init(None) is done at the start of main() (Python does it at import).

static const std::string DEST_IP = "192.168.1.100";   // base station IP
static const int BASE_PORT = 5000;                     // each camera gets its own port (+1, +2, ...)
static const int WIDTH = 1920, HEIGHT = 1080, FPS = 30;

static dai::Pipeline build_depthai_pipeline()
{
  dai::Pipeline pipeline;
  auto cam = pipeline.create<dai::node::ColorCamera>();
  cam->setResolution(dai::ColorCameraProperties::SensorResolution::THE_1080_P);
  cam->setFps(FPS);
  cam->setInterleaved(false);

  auto encoder = pipeline.create<dai::node::VideoEncoder>();
  // Encode ON the MyriadX — zero CPU cost
  encoder->setDefaultProfilePreset(FPS, dai::VideoEncoderProperties::Profile::H264_MAIN);
  encoder->setBitrateKbps(4000);

  auto xout = pipeline.create<dai::node::XLinkOut>();
  xout->setStreamName("h264");

  cam->video.link(encoder->input);
  encoder->bitstream.link(xout->input);
  return pipeline;
}

static std::string build_gst_pipeline(int port)
{
  // appsrc → mark as H264 → parse → packetize → UDP
  std::ostringstream os;
  os <<
    "appsrc name=src is-live=true block=true format=time " <<
    "caps=video/x-h264,stream-format=byte-stream,alignment=au ! " <<
    "h264parse ! rtph264pay config-interval=1 pt=96 ! " <<
    "udpsink host=" << DEST_IP << " port=" << port << " sync=false";
  return os.str();
}

static void stream_device(dai::DeviceInfo device_info, int port)
{
  GstElement * gst = gst_parse_launch(build_gst_pipeline(port).c_str(), nullptr);
  GstElement * appsrc = gst_bin_get_by_name(GST_BIN(gst), "src");
  gst_element_set_state(gst, GST_STATE_PLAYING);

  dai::Device device(build_depthai_pipeline(), device_info);
  auto q = device.getOutputQueue("h264", 30, false);
  guint64 pts = 0;
  while (true) {
    auto packet = q->get<dai::ImgFrame>();
    const auto & data = packet->getData();

    GstBuffer * buf = gst_buffer_new_allocate(nullptr, data.size(), nullptr);
    gst_buffer_fill(buf, 0, data.data(), data.size());
    GST_BUFFER_PTS(buf) = pts;
    GST_BUFFER_DURATION(buf) = GST_SECOND / FPS;
    pts += GST_BUFFER_DURATION(buf);

    GstFlowReturn ret;
    g_signal_emit_by_name(appsrc, "push-buffer", buf, &ret);
    gst_buffer_unref(buf);
  }
}

int main()
{
  gst_init(nullptr, nullptr);

  // Launch one thread per camera
  auto devices = dai::Device::getAllAvailableDevices();
  std::cout << "Found " << devices.size() << " OAK cameras" << std::endl;

  std::vector<std::thread> threads;
  for (size_t i = 0; i < devices.size(); ++i) {
    threads.emplace_back(stream_device, devices[i], BASE_PORT + static_cast<int>(i));
  }

  for (auto & t : threads) {
    t.join();
  }
  return 0;
}
