// Common base class of the camera classes.
//
// The Python CameraNode uses duck typing: it calls publish_feeds() on every
// camera and checks the optional methods with hasattr(self.camera, "...").
// C++ needs a common type, so every camera derives from CameraInterface and
// the has_*() methods play the role of hasattr().
#pragma once

#include <optional>
#include <string>

namespace camera_cpp
{

class CameraInterface
{
public:
  virtual ~CameraInterface() = default;

  // publish_feeds(devrule=None) for the OAK cameras, publish_feeds(camera_id)
  // for the RealSense / monocular cameras.
  virtual void publish_feeds(const std::optional<std::string> & devrule = std::nullopt) = 0;

  // hasattr(camera, "open_device")
  virtual bool has_open_device() const {return false;}
  virtual void open_device() {}

  // hasattr(camera, "close_device")
  virtual bool has_close_device() const {return false;}
  virtual void close_device() {}

  // hasattr(camera, "is_healthy")
  virtual bool has_is_healthy() const {return false;}
  virtual bool is_healthy(double /*timeout_sec*/) {return true;}

  // hasattr(camera, "is_open")
  virtual bool has_is_open() const {return false;}
  virtual bool is_open() {return true;}

  // hasattr(camera, "destroy_ros_entities")
  virtual bool has_destroy_ros_entities() const {return false;}
  virtual void destroy_ros_entities() {}
};

}  // namespace camera_cpp
