cmake_minimum_required(VERSION 3.8)
project(picar_cpp)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)

add_executable(lidar_sector_min src/lidar_sector_min.cpp)
ament_target_dependencies(lidar_sector_min rclcpp sensor_msgs std_msgs)

add_executable(depth_guard src/depth_guard.cpp)
ament_target_dependencies(depth_guard rclcpp std_msgs sensor_msgs)

install(TARGETS
  lidar_sector_min
  depth_guard
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()
