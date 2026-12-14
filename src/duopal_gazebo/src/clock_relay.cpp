// Forwards /clock_raw (one message per physics step) to /clock at a lower rate in simulated time.
#include <cstdint>
#include <memory>

#include <rclcpp/rclcpp.hpp>
#include <rosgraph_msgs/msg/clock.hpp>

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<rclcpp::Node>("clock_relay");
  const double rate = node->declare_parameter("rate", 250.0);
  const auto period = static_cast<int64_t>(1e9 / rate);
  auto publisher = node->create_publisher<rosgraph_msgs::msg::Clock>("/clock", rclcpp::ClockQoS());
  int64_t next = 0;
  auto subscription = node->create_subscription<rosgraph_msgs::msg::Clock>(
    "/clock_raw", rclcpp::ClockQoS(),
    [&](rosgraph_msgs::msg::Clock::UniquePtr message) {
      const int64_t now = message->clock.sec * 1000000000LL + message->clock.nanosec;
      // A clock that jumps back is a new simulation.
      if (now < next && now >= next - period) {
        return;
      }
      next = now - now % period + period;
      publisher->publish(std::move(message));
    });
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}
