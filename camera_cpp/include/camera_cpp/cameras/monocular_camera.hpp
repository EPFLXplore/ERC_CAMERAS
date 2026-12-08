#pragma once

#include <optional>
#include <string>

#include "camera_cpp/camera_interface.hpp"

namespace camera_cpp
{

class CameraNode;

class MonocularCamera : public CameraInterface
{
public:
  explicit MonocularCamera(CameraNode * node);

  void publish_feeds(const std::optional<std::string> & camera_id = std::nullopt) override;

  CameraNode * node;
};

}  // namespace camera_cpp
