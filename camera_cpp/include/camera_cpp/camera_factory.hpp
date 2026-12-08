#pragma once

#include <memory>

#include "camera_cpp/camera_interface.hpp"

namespace camera_cpp
{

class CameraNode;

class CameraFactory
{
public:
  static std::shared_ptr<CameraInterface> create_camera(CameraNode * node);
};

}  // namespace camera_cpp
