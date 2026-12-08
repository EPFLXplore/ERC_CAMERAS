# camera_cpp

C++ port of the `camera` package (same folder `ERC_CAMERAS`). It's a
file-by-file and class-by-class translation: same executables, parameters,
topics, services, lifecycle behaviour, logic and comments. The Python package
is untouched; both can be built side by side.

| Python (`camera/`) | C++ (`camera_cpp/`) | Executable |
|---|---|---|
| `camera/camera_node.py` | `src/camera_node.cpp`, `include/camera_cpp/camera_node.hpp` | `camera` |
| `camera/camera_factory.py` | `src/camera_factory.cpp`, `include/camera_cpp/camera_factory.hpp` | (part of `camera`) |
| `camera/cameras/oakd_stereo_camera.py` | `src/cameras/oakd_stereo_camera.cpp` + `.hpp` | (part of `camera`) |
| `camera/cameras/oak1w_stereo_camera.py` | `src/cameras/oak1w_stereo_camera.cpp` + `.hpp` | (part of `camera`) |
| `camera/cameras/realsense_stereo_camera.py` | `src/cameras/realsense_stereo_camera.cpp` + `.hpp` | (part of `camera`) |
| `camera/cameras/monocular_camera.py` | `src/cameras/monocular_camera.cpp` + `.hpp` | (part of `camera`) |
| `camera/gst_camera_bridge.py` | `src/gst_camera_bridge.cpp` | `gst_camera_bridge` |
| `camera/cameras/cs_camera_feed.py` | `src/cameras/cs_camera_feed.cpp` | `cs_camera_feed` |
| `camera/cameras/test.py` | `src/cameras/test.cpp` | `camera_test` ("test" is reserved by CMake) |
| `launch/*.py`, `configs/` | same files, `package='camera_cpp'` | |

Two files have no Python counterpart:

- `include/camera_cpp/camera_interface.hpp`: common base class of the cameras.
  Its `has_*()` methods replace Python's `hasattr(self.camera, ...)`.
- `include/camera_cpp/utils.hpp`: stand-ins for Python built-ins
  (`threading.Thread` with `join(timeout)` / `is_alive()` / daemon,
  `time.monotonic()`, `time.time()`, `cv_bridge.cv2_to_compressed_imgmsg`).

## Differences forced by C++

- **Plain publishers on the lifecycle node.** rclpy's `LifecycleNode.create_publisher()`
  returns a normal publisher. rclcpp_lifecycle returns a `LifecyclePublisher`
  that drops messages until activated, so the node creates plain
  `rclcpp::Publisher`s (`create_plain_publisher`) to keep the Python behaviour.
- **Optional libraries.** depthai and librealsense2 are detected at build time.
  If one is missing, its cameras are not compiled, and asking for that
  `camera_type` logs the same "requires ... which is not installed" error as the
  Python factory. `gst_camera_bridge` and `cs_camera_feed` are only built when
  `libgstreamer1.0-dev` is installed.
- **`RESOLUTION_MAP` (OAK-D)** mixes RGB and mono enum keys in one Python dict.
  It is split into `RESOLUTION_MAP_RGB` and `RESOLUTION_MAP_MONO`, because a C++
  map needs a single key type.
- **Depth averaging with `number_of_frames_to_average = 0`.** Python's `np.mean` of
  an empty deque raises and kills the publish thread. The C++ version skips the
  frame instead.

## Build

```bash
colcon build --packages-select custom_msg camera_cpp
```

Build dependencies are the depthai, OpenCV and GStreamer dev packages
(`ros-humble-depthai`, `libopencv-dev`, `libgstreamer1.0-dev`), plus
`ros-humble-librealsense2` for the RealSense camera.

To switch a launch file to the C++ nodes, use the copies in `camera_cpp/launch`
(`ros2 launch camera_cpp camera_node_hd.launch.py`), or change `package='camera'`
to `package='camera_cpp'` in your own launch file.
