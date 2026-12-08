// Small helpers that stand in for Python built-ins used by the original
// camera package (threading.Thread, time.monotonic(), time.time(),
// cv_bridge.cv2_to_compressed_imgmsg). They have no Python file of their own.
#pragma once

#include <atomic>
#include <chrono>
#include <condition_variable>
#include <functional>
#include <iostream>
#include <memory>
#include <mutex>
#include <sstream>
#include <string>
#include <thread>
#include <vector>

#include <opencv2/imgcodecs.hpp>
#include <sensor_msgs/msg/compressed_image.hpp>

namespace camera_cpp
{

// time.monotonic()
inline double monotonic()
{
  return std::chrono::duration<double>(
    std::chrono::steady_clock::now().time_since_epoch()).count();
}

// time.time()
inline double time_time()
{
  return std::chrono::duration<double>(
    std::chrono::system_clock::now().time_since_epoch()).count();
}

// time.sleep()
inline void sleep_s(double seconds)
{
  std::this_thread::sleep_for(std::chrono::duration<double>(seconds));
}

// Python repr() of a string: 'abc'
inline std::string repr(const std::string & s)
{
  return "'" + s + "'";
}

// Python str() of a list of strings: ['a', 'b']
inline std::string repr_list(const std::vector<std::string> & v)
{
  std::ostringstream os;
  os << "[";
  for (size_t i = 0; i < v.size(); ++i) {
    os << (i ? ", " : "") << repr(v[i]);
  }
  os << "]";
  return os.str();
}

template<typename T>
inline std::string str_list(const std::vector<T> & v)
{
  std::ostringstream os;
  os << "[";
  for (size_t i = 0; i < v.size(); ++i) {
    os << (i ? ", " : "") << v[i];
  }
  os << "]";
  return os.str();
}

// cv_bridge.CvBridge().cv2_to_compressed_imgmsg(frame, dst_format)
// Same behaviour as the Python cv_bridge: imencode('.' + dst_format) and
// msg.format = dst_format, header left at its default value.
// (The C++ cv_bridge::CvImage::toCompressedImageMsg writes a different
// `format` string, so it is not used here to keep the messages identical.)
inline sensor_msgs::msg::CompressedImage cv2_to_compressed_imgmsg(
  const cv::Mat & frame, const std::string & dst_format = "jpg")
{
  sensor_msgs::msg::CompressedImage msg;
  msg.format = dst_format;
  std::vector<uchar> buf;
  if (!cv::imencode("." + dst_format, frame, buf)) {
    throw std::runtime_error("Image cannot be compressed (dst_format " + dst_format + ")");
  }
  msg.data.assign(buf.begin(), buf.end());
  return msg;
}

// threading.Thread(target=..., daemon=True)
// - start() / is_alive() / join(timeout) like Python.
// - "daemon": a thread still running when its Thread object is destroyed is
//   detached instead of blocking (Python never waits for daemon threads).
// - an exception escaping the target is printed and ends the thread, as an
//   unhandled exception does in a Python thread.
class Thread
{
public:
  explicit Thread(std::function<void()> target)
  : target_(std::move(target)), state_(std::make_shared<State>()) {}

  ~Thread()
  {
    if (thread_.joinable()) {
      if (is_alive()) {
        thread_.detach();
      } else {
        thread_.join();
      }
    }
  }

  Thread(const Thread &) = delete;
  Thread & operator=(const Thread &) = delete;

  void start()
  {
    state_->alive = true;
    auto state = state_;
    auto target = target_;
    thread_ = std::thread([state, target]() {
          try {
            target();
          } catch (const std::exception & e) {
            std::cerr << "Exception in thread: " << e.what() << std::endl;
          } catch (...) {
            std::cerr << "Exception in thread: unknown exception" << std::endl;
          }
          {
            std::lock_guard<std::mutex> lk(state->m);
            state->alive = false;
          }
          state->cv.notify_all();
        });
  }

  bool is_alive() const
  {
    return state_->alive;
  }

  // join(timeout=...): wait at most `timeout` seconds, like Python.
  void join(double timeout)
  {
    {
      std::unique_lock<std::mutex> lk(state_->m);
      state_->cv.wait_for(
        lk, std::chrono::duration<double>(timeout), [this]() {return !state_->alive;});
    }
    if (!state_->alive && thread_.joinable()) {
      thread_.join();
    }
  }

private:
  struct State
  {
    std::mutex m;
    std::condition_variable cv;
    std::atomic<bool> alive{false};
  };

  std::function<void()> target_;
  std::shared_ptr<State> state_;
  std::thread thread_;
};

}  // namespace camera_cpp
