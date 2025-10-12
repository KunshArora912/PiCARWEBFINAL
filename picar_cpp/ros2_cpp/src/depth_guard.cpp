#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/float32.hpp>
#include <std_msgs/msg/bool.hpp>
#include <cmath>

class DepthGuard : public rclcpp::Node {
public:
  DepthGuard() : Node("depth_guard") {
    this->declare_parameter<double>("unsafe_threshold_m", 0.35);
    pub_ = this->create_publisher<std_msgs::msg::Bool>("/guard/unsafe", 10);
    sub_ = this->create_subscription<std_msgs::msg::Float32>(
      "/front_min_depth", 10,
      std::bind(&DepthGuard::onDepth, this, std::placeholders::_1));
  }
private:
  void onDepth(const std_msgs::msg::Float32::SharedPtr d){
    const double th = this->get_parameter("unsafe_threshold_m").as_double();
    std_msgs::msg::Bool b;
    b.data = (std::isfinite(d->data) && d->data < th);
    pub_->publish(b);
  }
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr pub_;
  rclcpp::Subscription<std_msgs::msg::Float32>::SharedPtr sub_;
};

int main(int argc, char** argv){
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<DepthGuard>());
  rclcpp::shutdown();
  return 0;
}
