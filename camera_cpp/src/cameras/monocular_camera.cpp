#include "camera_cpp/cameras/monocular_camera.hpp"

#include <string>

#include <opencv2/videoio.hpp>

#include "camera_cpp/camera_node.hpp"
#include "camera_cpp/utils.hpp"

namespace camera_cpp
{

MonocularCamera::MonocularCamera(CameraNode * node)
{
  this->node = node;
  // self.bridge = CvBridge() -> cv2_to_compressed_imgmsg() in utils.hpp
}

void MonocularCamera::publish_feeds(const std::optional<std::string> & camera_id)
{
  cv::VideoCapture camera(camera_id.value_or(""), cv::CAP_V4L);
  camera.set(cv::CAP_PROP_FOURCC, cv::VideoWriter::fourcc('M', 'J', 'P', 'G'));
  camera.set(cv::CAP_PROP_FPS, static_cast<double>(this->node->fps));

  double previous_time = 0;
  while (!this->node->stopped) {
    cv::Mat frame;
    bool ret = camera.read(frame);
    (void)ret;

    if (!frame.empty()) {
      auto compressed_image = cv2_to_compressed_imgmsg(frame);

      double current_time = time_time();
      auto bw = this->node->calculate_bandwidth(
        current_time, previous_time, compressed_image.data.size());
      previous_time = current_time;

      this->node->cam_pubs->publish(compressed_image);
      this->node->cam_bw->publish(bw);
    }
  }

  camera = cv::VideoCapture(camera_id.value_or(""), cv::CAP_V4L);
  camera.set(cv::CAP_PROP_FOURCC, cv::VideoWriter::fourcc('M', 'J', 'P', 'G'));
  camera.set(cv::CAP_PROP_FPS, static_cast<double>(this->node->fps));
}

}  // namespace camera_cpp
