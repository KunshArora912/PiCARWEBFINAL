## ROS 2 C++ (rclcpp) prototypes

I initially prototyped core safety/obstacle logic in **C++ (rclcpp)** and kept these nodes available alongside the Python server for comparison and benchmarking.

- **Package:** `ros2_cpp/picar_cpp`
- **Nodes:**
  - `lidar_sector_min`: Computes min range in a configurable front sector from `/scan` and publishes `/front_min_range` and `/front_clear`.
  - `depth_guard`: Consumes a scalar depth estimate (e.g., `/front_min_depth`) and publishes `/guard/unsafe` with simple hysteresis via thresholding.
- **Why Python for final demo?** Faster iteration for the web UI (**Flask + Socket.IO**), stream handling (depth/MJPEG), and quick tuning of guard parameters. The C++ nodes remain as proof of approach and can replace the Python path if desired.

**Build & Run**
```bash
cd ros2_cpp
colcon build --packages-select picar_cpp
. install/setup.bash
ros2 run picar_cpp lidar_sector_min
ros2 run picar_cpp depth_guard
```
