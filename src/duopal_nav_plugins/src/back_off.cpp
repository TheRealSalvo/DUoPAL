#include <algorithm>
#include <cmath>
#include <memory>
#include <mutex>

#include "duopal_interfaces/action/back_off.hpp"
#include "duopal_interfaces/msg/traffic_flags.hpp"
#include "geometry_msgs/msg/pose2_d.hpp"
#include "nav2_behaviors/timed_behavior.hpp"
#include "nav2_util/robot_utils.hpp"
#include "pluginlib/class_list_macros.hpp"
#include "tf2/utils.h"

namespace duopal_nav_plugins
{

using Action = duopal_interfaces::action::BackOff;
using Flags = duopal_interfaces::msg::TrafficFlags;

// Translates away from the other robot, straight or at 45 degrees, while the footprint stays free.
class BackOff : public nav2_behaviors::TimedBehavior<Action>
{
public:
  void onConfigure() override
  {
    auto node = node_.lock();
    subscription_ = node->create_subscription<Flags>(
      "traffic/flags", rclcpp::QoS(1),
      [this](Flags::SharedPtr msg) {
        std::lock_guard<std::mutex> lock(mutex_);
        flags_ = msg;
      });
  }

  nav2_behaviors::Status onRun(const std::shared_ptr<const Action::Goal> command) override
  {
    distance_ = command->distance;
    speed_ = std::min(command->speed, 0.1);
    if (distance_ <= 0.0 || speed_ <= 0.0) {
      return nav2_behaviors::Status::FAILED;
    }
    begin_ = clock_->now();
    moving_ = false;
    reported_ = false;
    moved_ = 0.0;
    return nav2_behaviors::Status::SUCCEEDED;
  }

  nav2_behaviors::Status onCycleUpdate() override
  {
    Flags::SharedPtr flags;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      flags = flags_;
    }
    geometry_msgs::msg::Pose2D current;
    if (!flags || !pose(current)) {
      return finish(false, "no pose");
    }
    if (!moving_) {
      return choose(current, *flags);
    }
    moved_ = (current.x - from_.x) * std::cos(direction_) +
      (current.y - from_.y) * std::sin(direction_);
    const double remaining = distance_ - moved_;
    if (remaining <= 0.02) {
      return finish(true, "done");
    }
    if (!free(current, direction_, std::min(remaining, look_ahead_))) {
      return finish(true, "blocked on the way");
    }
    if ((clock_->now() - start_).seconds() > 3.0 * distance_ / speed_ + 2.0) {
      return finish(false, "timed out");
    }
    drive(current);
    auto feedback = std::make_shared<Action::Feedback>();
    feedback->moved = moved_;
    action_server_->publish_feedback(feedback);
    return nav2_behaviors::Status::RUNNING;
  }

private:
  // Takes the first free direction; holds still while there is none.
  nav2_behaviors::Status choose(const geometry_msgs::msg::Pose2D & current, const Flags & flags)
  {
    if (!flags.estop) {
      return finish(true, "no longer e-stopped");
    }
    geometry_msgs::msg::PoseStamped other, seen;
    other.header.frame_id = "map";
    other.pose.position = flags.other;
    other.pose.orientation.w = 1.0;
    if (!nav2_util::transformPoseInTargetFrame(
        other, seen, *tf_, global_frame_, transform_tolerance_))
    {
      return finish(false, "no transform");
    }
    const double away = std::atan2(
      current.y - seen.pose.position.y, current.x - seen.pose.position.x);
    for (const double turn : {0.0, M_PI / 4.0, -M_PI / 4.0}) {
      if (free(current, away + turn, look_ahead_)) {
        moving_ = true;
        direction_ = away + turn;
        from_ = current;
        start_ = clock_->now();
        RCLCPP_INFO(
          logger_, "%s: backing off at %.0f deg from the straight line, other robot %.2f m away",
          behavior_name_.c_str(), turn * 180.0 / M_PI,
          std::hypot(current.x - seen.pose.position.x, current.y - seen.pose.position.y));
        drive(current);
        return nav2_behaviors::Status::RUNNING;
      }
    }
    if (!reported_) {
      reported_ = true;
      RCLCPP_WARN(logger_, "%s: all directions blocked, waiting", behavior_name_.c_str());
    }
    stopRobot();
    if ((clock_->now() - begin_).seconds() > 30.0) {
      return finish(false, "blocked");
    }
    return nav2_behaviors::Status::RUNNING;
  }

  bool free(const geometry_msgs::msg::Pose2D & from, double direction, double step)
  {
    geometry_msgs::msg::Pose2D next = from;
    next.x += step * std::cos(direction);
    next.y += step * std::sin(direction);
    return collision_checker_->isCollisionFree(next);
  }

  void drive(const geometry_msgs::msg::Pose2D & current)
  {
    auto command = std::make_unique<geometry_msgs::msg::Twist>();
    command->linear.x = speed_ * std::cos(direction_ - current.theta);
    command->linear.y = speed_ * std::sin(direction_ - current.theta);
    vel_pub_->publish(std::move(command));
  }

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

  nav2_behaviors::Status finish(bool done, const char * why)
  {
    stopRobot();
    auto result = std::make_shared<Action::Result>();
    result->done = done;
    result->moved = moved_;
    result->total_elapsed_time = clock_->now() - begin_;
    RCLCPP_INFO(
      logger_, "%s: moved %.2f of %.2f m, %s", behavior_name_.c_str(), moved_, distance_, why);
    if (done) {
      action_server_->succeeded_current(result);
      return nav2_behaviors::Status::SUCCEEDED;
    }
    action_server_->terminate_current(result);
    return nav2_behaviors::Status::FAILED;
  }

  const double look_ahead_{0.05};
  rclcpp::Subscription<Flags>::SharedPtr subscription_;
  std::mutex mutex_;
  Flags::SharedPtr flags_;
  geometry_msgs::msg::Pose2D from_;
  rclcpp::Time begin_, start_;
  double distance_{0.0}, speed_{0.0}, moved_{0.0}, direction_{0.0};
  bool moving_{false}, reported_{false};
};

}  // namespace duopal_nav_plugins

PLUGINLIB_EXPORT_CLASS(duopal_nav_plugins::BackOff, nav2_core::Behavior)
