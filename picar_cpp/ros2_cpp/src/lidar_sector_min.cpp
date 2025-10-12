#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/laser_scan.hpp>
#include <std_msgs/msg/bool.hpp>
#include <std_msgs/msg/float32.hpp>
#include <algorithm>
#include <limits>
#include <cmath>

class LidarSectorMin : public rclcpp::Node {
public:
  LidarSectorMin() : Node("lidar_sector_min") {
    this->declare_parameter<double>("deg_half_width", 15.0);
    this->declare_parameter<double>("unsafe_threshold_m", 0.35);

    pub_clear_ = this->create_publisher<std_msgs::msg::Bool>("/front_clear", 10);
    pub_min_   = this->create_publisher<std_msgs::msg::Float32>("/front_min_range", 10);

    sub_ = this->create_subscription<sensor_msgs::msg::LaserScan>(
      "/scan", 10,
      std::bind(&LidarSectorMin::onScan, this, std::placeholders::_1));
  }

private:
  void onScan(const sensor_msgs::msg::LaserScan::SharedPtr msg) {
    const double half_deg = this->get_parameter("deg_half_width").as_double();
    const double unsafe_t = this->get_parameter("unsafe_threshold_m").as_double();

    // Compute indices for [-half_deg, +half_deg]
    const double ang0 = -half_deg * M_PI / 180.0;
    const double ang1 =  half_deg * M_PI / 180.0;

    int i0 = static_cast<int>(std::floor((ang0 - msg->angle_min) / msg->angle_increment));
    int i1 = static_cast<int>(std::ceil ((ang1 - msg->angle_min) / msg->angle_increment));

    i0 = std::max(0, std::min(i0, static_cast<int>(msg->ranges.size()) - 1));
    i1 = std::max(0, std::min(i1, static_cast<int>(msg->ranges.size()) - 1));
    if (i1 < i0) std::swap(i0, i1);

    float mn = std::numeric_limits<float>::infinity();
    for (int i = i0; i <= i1; ++i) {
      const float r = msg->ranges[i];
      if (std::isfinite(r)) mn = std::min(mn, r);
    }

    std_msgs::msg::Float32 min_msg;
    min_msg.data = std::isfinite(mn) ? mn : 10.0f;
    pub_min_->publish(min_msg);

    std_msgs::msg::Bool clear_msg;
    clear_msg.data = (min_msg.data >= unsafe_t);
    pub_clear_->publish(clear_msg);
  }

  rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr sub_;
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr pub_clear_;
  rclcpp::Publisher<std_msgs::msg::Float32>::SharedPtr pub_min_;
};

int main(int argc, char** argv){
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<LidarSectorMin>());
  rclcpp::shutdown();
  return 0;
}
