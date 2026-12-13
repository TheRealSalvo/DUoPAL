#include <algorithm>
#include <cmath>
#include <memory>

#include "duopal_interfaces/action/keep_right.hpp"
#include "geometry_msgs/msg/pose2_d.hpp"
#include "nav2_behaviors/timed_behavior.hpp"
#include "nav2_util/robot_utils.hpp"
#include "pluginlib/class_list_macros.hpp"
#include "tf2/utils.h"

namespace duopal_nav_plugins
{

using Action = duopal_interfaces::action::KeepRight;

// Strafes to the right of the starting heading, checking the footprint ahead of every step.
class KeepRight : public nav2_behaviors::TimedBehavior<Action>
{
public:
  nav2_behaviors::Status onRun(const std::shared_ptr<const Action::Goal> command) override
  {
    offset_ = command->offset;
    speed_ = command->speed;
    if (offset_ <= 0.0 || speed_ <= 0.0 || !pose(start_)) {
      return nav2_behaviors::Status::FAILED;
    }
    begin_ = clock_->now();
    shifted_ = 0.0;
    return nav2_behaviors::Status::SUCCEEDED;
  }

  nav2_behaviors::Status onCycleUpdate() override
  {
    geometry_msgs::msg::Pose2D current;
    if (!pose(current)) {
      return finish(false);
    }
    const double right_x = std::sin(start_.theta), right_y = -std::cos(start_.theta);
    shifted_ = (current.x - start_.x) * right_x + (current.y - start_.y) * right_y;
    const double remaining = offset_ - shifted_;
    if (remaining <= 0.02) {
      return finish(true);
    }
    geometry_msgs::msg::Pose2D next = current;
    next.x += right_x * std::min(remaining, look_ahead_);
    next.y += right_y * std::min(remaining, look_ahead_);
    if (!collision_checker_->isCollisionFree(next) ||
      (clock_->now() - begin_).seconds() > 3.0 * offset_ / speed_ + 2.0)
    {
      return finish(false);
    }
    auto command = std::make_unique<geometry_msgs::msg::Twist>();
    command->linear.y = -std::min(speed_, std::max(0.05, 2.0 * remaining));
    vel_pub_->publish(std::move(command));
    auto feedback = std::make_shared<Action::Feedback>();
    feedback->shifted = shifted_;
    action_server_->publish_feedback(feedback);
    return nav2_behaviors::Status::RUNNING;
  }

private:
  bool pose(geometry_msgs::msg::Pose2D & out)
  {
    geometry_msgs::msg::PoseStamped current;
    if (!nav2_util::getCurrentPose(
        current, *tf_, global_frame_, robot_base_frame_, transform_tolerance_))
    {
      return false;
    }
    out.x = current.pose.position.x;
    out.y = current.pose.position.y;
    out.theta = tf2::getYaw(current.pose.orientation);
    return true;
  }

  nav2_behaviors::Status finish(bool done)
  {
    stopRobot();
    auto result = std::make_shared<Action::Result>();
    result->done = done;
    result->shifted = shifted_;
    result->total_elapsed_time = clock_->now() - begin_;
    RCLCPP_INFO(
      logger_, "%s: shifted %.2f of %.2f m%s", behavior_name_.c_str(), shifted_, offset_,
      done ? "" : ", blocked");
    if (done) {
      action_server_->succeeded_current(result);
      return nav2_behaviors::Status::SUCCEEDED;
    }
    action_server_->terminate_current(result);
    return nav2_behaviors::Status::FAILED;
  }

  const double look_ahead_{0.05};
  geometry_msgs::msg::Pose2D start_;
  rclcpp::Time begin_;
  double offset_{0.0}, speed_{0.0}, shifted_{0.0};
};

}  // namespace duopal_nav_plugins

PLUGINLIB_EXPORT_CLASS(duopal_nav_plugins::KeepRight, nav2_core::Behavior)
