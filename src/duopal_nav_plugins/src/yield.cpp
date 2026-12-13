#include <memory>
#include <mutex>
#include <string>
#include <vector>

#include "duopal_interfaces/action/yield.hpp"
#include "duopal_interfaces/msg/traffic_flags.hpp"
#include "nav2_behaviors/timed_behavior.hpp"
#include "pluginlib/class_list_macros.hpp"

namespace duopal_nav_plugins
{

using Action = duopal_interfaces::action::Yield;
using Flags = duopal_interfaces::msg::TrafficFlags;

// Publishes zero velocity until the flags named in "<name>.flags" are all false.
class Yield : public nav2_behaviors::TimedBehavior<Action>
{
public:
  void onConfigure() override
  {
    auto node = node_.lock();
    watched_ = node->declare_parameter(
      behavior_name_ + ".flags",
      std::vector<std::string>{"yield_right", "corridor_occupied", "slot_conflict"});
    subscription_ = node->create_subscription<Flags>(
      "traffic/flags", rclcpp::QoS(1),
      [this](Flags::SharedPtr msg) {
        std::lock_guard<std::mutex> lock(mutex_);
        flags_ = msg;
      });
  }

  nav2_behaviors::Status onRun(const std::shared_ptr<const Action::Goal> command) override
  {
    timeout_ = command->timeout;
    start_ = clock_->now();
    reason_.clear();
    return nav2_behaviors::Status::SUCCEEDED;
  }

  nav2_behaviors::Status onCycleUpdate() override
  {
    stopRobot();
    Flags::SharedPtr flags;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      flags = flags_;
    }
    const double waited = (clock_->now() - start_).seconds();
    const bool cleared = flags && !any(*flags);
    if (flags && flags->reason != reason_) {
      reason_ = flags->reason;
      auto feedback = std::make_shared<Action::Feedback>();
      feedback->reason = reason_;
      action_server_->publish_feedback(feedback);
    }
    if (!cleared && waited < timeout_) {
      return nav2_behaviors::Status::RUNNING;
    }
    auto result = std::make_shared<Action::Result>();
    result->cleared = cleared;
    result->waited = waited;
    result->total_elapsed_time = clock_->now() - start_;
    RCLCPP_INFO(
      logger_, "%s: waited %.1f s, %s", behavior_name_.c_str(), waited,
      cleared ? "cleared" : "timed out");
    // Sends the full result; the base class call that follows finds no active goal.
    action_server_->succeeded_current(result);
    return nav2_behaviors::Status::SUCCEEDED;
  }

private:
  bool any(const Flags & f) const
  {
    for (const auto & name : watched_) {
      if ((name == "yield_right" && f.yield_right) || (name == "head_on" && f.head_on) ||
        (name == "corridor_occupied" && f.corridor_occupied) ||
        (name == "slot_conflict" && f.slot_conflict) || (name == "estop" && f.estop))
      {
        return true;
      }
    }
    return false;
  }

  std::vector<std::string> watched_;
  rclcpp::Subscription<Flags>::SharedPtr subscription_;
  std::mutex mutex_;
  Flags::SharedPtr flags_;
  rclcpp::Time start_;
  double timeout_{0.0};
  std::string reason_;
};

}  // namespace duopal_nav_plugins

PLUGINLIB_EXPORT_CLASS(duopal_nav_plugins::Yield, nav2_core::Behavior)
