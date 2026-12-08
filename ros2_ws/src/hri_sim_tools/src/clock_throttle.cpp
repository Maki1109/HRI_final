// Giảm tần số /clock cho các node Python trên sim.
// Gazebo phát /clock ở mỗi bước vật lý (~150-330 Hz). Mỗi node rclpy có use_sim_time tốn ~25% CPU chỉ để nhận nó,
// 8 node -> hơn 2 nhân CPU, làm TF trễ, AMCL lạc, costmap có vật cản ma. Node C++ này phát lại /clock ở `rate` Hz
// (theo thời gian mô phỏng) lên /clock_throttled; launch của hri_perception remap /clock -> /clock_throttled.
#include <rclcpp/rclcpp.hpp>
#include <rosgraph_msgs/msg/clock.hpp>

class ClockThrottle : public rclcpp::Node {
public:
  ClockThrottle() : Node("clock_throttle") {
    double rate = declare_parameter("rate", 50.0);
    period_ns_ = static_cast<int64_t>(1e9 / rate);
    pub_ = create_publisher<rosgraph_msgs::msg::Clock>("/clock_throttled", rclcpp::ClockQoS());
    sub_ = create_subscription<rosgraph_msgs::msg::Clock>(
      "/clock", rclcpp::ClockQoS(), [this](rosgraph_msgs::msg::Clock::ConstSharedPtr m) {
        int64_t t = rclcpp::Time(m->clock).nanoseconds();
        if (t < last_ns_ || t - last_ns_ >= period_ns_) {   // t < last: sim được reset
          last_ns_ = t;
          pub_->publish(*m);
        }
      });
  }

private:
  int64_t period_ns_{20000000};
  int64_t last_ns_{0};
  rclcpp::Publisher<rosgraph_msgs::msg::Clock>::SharedPtr pub_;
  rclcpp::Subscription<rosgraph_msgs::msg::Clock>::SharedPtr sub_;
};

int main(int argc, char ** argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<ClockThrottle>());
  rclcpp::shutdown();
  return 0;
}
