# ROS 2 C++ prototypes (rclcpp)

This folder contains small rclcpp nodes I tried first before settling on Python for faster UI + iteration. They run alongside the Python Flask/Socket.IO control server.

## Package: `picar_cpp`
- `lidar_sector_min`: subscribes to `/scan` and publishes:
  - `/front_min_range` (std_msgs/Float32): minimum range in a ±15° front sector (configurable).
  - `/front_clear` (std_msgs/Bool): `true` if min >= threshold (default 0.35 m).
- `depth_guard`: subscribes to `/front_min_depth` (Float32) and publishes `/guard/unsafe` (Bool) when below threshold.

### Build
```bash
colcon build --packages-select picar_cpp
. install/setup.bash
```

### Run
```bash
# terminal 1
ros2 run picar_cpp lidar_sector_min --ros-args -p deg_half_width:=15 -p unsafe_threshold_m:=0.35

# terminal 2
ros2 run picar_cpp depth_guard --ros-args -p unsafe_threshold_m:=0.35
```

> Note: The end-to-end demo uses Python (`rclpy + Flask`) for rapid iteration of the UI/streams and safety tuning. These C++ nodes show the initial rclcpp path I explored.
