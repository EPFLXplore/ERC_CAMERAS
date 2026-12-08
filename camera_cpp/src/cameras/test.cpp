#include <iostream>
#include <map>
#include <memory>
#include <string>
#include <vector>

/**
 * 8/12/2026
 * Test program for the camera (OAK-D)
 * If this insn't used in nav PLS remove it
 * As HDS doesn't for sure.
 */


#include <depthai/depthai.hpp>
#include <opencv2/core.hpp>
#include <opencv2/imgproc.hpp>

// Weights to use when blending depth/rgb image (should equal 1.0)
static float rgbWeight = 0.4f;
static float depthWeight = 0.6f;

static float alpha = 0.0f;

/**
 * Update the rgb and depth weights used to blend depth/rgb image
 *
 * @param[in] percent_rgb The rgb weight expressed as a percentage (0..100)
 */
[[maybe_unused]] static void updateBlendWeights(int percent_rgb, void *)
{
  rgbWeight = static_cast<float>(percent_rgb) / 100.0f;
  depthWeight = 1.0f - rgbWeight;
}


int main()
{
  int fps = 30;
  // The disparity is computed at this resolution, then upscaled to RGB resolution
  auto monoResolution = dai::MonoCameraProperties::SensorResolution::THE_720_P;

  // Create pipeline
  dai::Pipeline pipeline;
  dai::Device device;
  std::vector<std::string> queueNames;

  // Define sources and outputs
  auto camRgb = pipeline.create<dai::node::Camera>();
  auto left = pipeline.create<dai::node::MonoCamera>();
  auto right = pipeline.create<dai::node::MonoCamera>();
  auto stereo = pipeline.create<dai::node::StereoDepth>();

  auto rgbOut = pipeline.create<dai::node::XLinkOut>();
  auto disparityOut = pipeline.create<dai::node::XLinkOut>();

  rgbOut->setStreamName("rgb");
  queueNames.push_back("rgb");
  disparityOut->setStreamName("disp");
  queueNames.push_back("disp");

  // Properties
  auto rgbCamSocket = dai::CameraBoardSocket::CAM_A;

  camRgb->setBoardSocket(rgbCamSocket);
  camRgb->setSize(1280, 720);
  camRgb->setFps(fps);

  // For now, RGB needs fixed focus to properly align with depth.
  // This value was used during calibration
  try {
    auto calibData = device.readCalibration2();
    auto lensPosition = calibData.getLensPosition(rgbCamSocket);
    if (lensPosition) {
      camRgb->initialControl.setManualFocus(lensPosition);
    }
  } catch (...) {
    throw;
  }
  left->setResolution(monoResolution);
  left->setCamera("left");
  left->setFps(fps);
  right->setResolution(monoResolution);
  right->setCamera("right");
  right->setFps(fps);

  stereo->setDefaultProfilePreset(dai::node::StereoDepth::PresetMode::HIGH_DENSITY);
  // LR-check is required for depth alignment
  stereo->setLeftRightCheck(true);
  stereo->setDepthAlign(rgbCamSocket);

  // Linking
  camRgb->video.link(rgbOut->input);
  left->out.link(stereo->left);
  right->out.link(stereo->right);
  stereo->disparity.link(disparityOut->input);

  camRgb->setMeshSource(dai::CameraProperties::WarpMeshSource::CALIBRATION);
  if (true) {   // if alpha is not None
    camRgb->setCalibrationAlpha(alpha);
    stereo->setAlphaScaling(alpha);
  }

  // Connect to device and start pipeline
  {  // with device:
    device.startPipeline(pipeline);

    cv::Mat frameRgb;
    cv::Mat frameDisp;

    // Configure windows; trackbar adjusts blending ratio of rgb/depth
    std::string rgbWindowName = "rgb";
    std::string depthWindowName = "depth";
    std::string blendedWindowName = "rgb-depth";
    // cv::namedWindow(rgbWindowName);
    // cv::namedWindow(depthWindowName);
    // cv::namedWindow(blendedWindowName);
    // cv::createTrackbar("RGB Weight %", blendedWindowName, nullptr, 100, updateBlendWeights);

    while (true) {
      std::map<std::string, std::shared_ptr<dai::ImgFrame>> latestPacket;
      latestPacket["rgb"] = nullptr;
      latestPacket["disp"] = nullptr;

      auto queueEvents = device.getQueueEvents(std::vector<std::string>{"rgb", "disp"});
      for (const auto & queueName : queueEvents) {
        auto packets = device.getOutputQueue(queueName)->tryGetAll<dai::ImgFrame>();
        if (packets.size() > 0) {
          latestPacket[queueName] = packets.back();
        }
      }

      if (latestPacket["rgb"] != nullptr) {
        frameRgb = latestPacket["rgb"]->getCvFrame();
        std::cout << "rgb" << std::endl;
        // cv::imshow(rgbWindowName, frameRgb);
      }

      if (latestPacket["disp"] != nullptr) {
        frameDisp = latestPacket["disp"]->getFrame(true);
        auto maxDisparity = stereo->initialConfig.getMaxDisparity();
        // Optional, extend range 0..95 -> 0..255, for a better visualisation
        if (1) {frameDisp.convertTo(frameDisp, CV_8UC1, 255. / maxDisparity);}
        // Optional, apply false colorization
        if (1) {cv::applyColorMap(frameDisp, frameDisp, cv::COLORMAP_HOT);}
        frameDisp = frameDisp.isContinuous() ? frameDisp : frameDisp.clone();
        std::cout << "depth" << std::endl;
        // cv::imshow(depthWindowName, frameDisp);
      }

      // Blend when both received
      if (!frameRgb.empty() && !frameDisp.empty()) {
        // Need to have both frames in BGR format before blending
        if (frameDisp.channels() < 3) {
          cv::cvtColor(frameDisp, frameDisp, cv::COLOR_GRAY2BGR);
        }
        cv::Mat blended;
        cv::addWeighted(frameRgb, rgbWeight, frameDisp, depthWeight, 0, blended);
        // cv::imshow(blendedWindowName, blended);
        frameRgb = cv::Mat();
        frameDisp = cv::Mat();
        std::cout << "both" << std::endl;
      }

      // if (cv::waitKey(1) == 'q') {
      //     break;
      // }
    }
  }
  return 0;
}
