// Copyright 2022, ICube Laboratory, University of Strasbourg
// Modified 2026 by Salvatore Attanasio (DUoPAL).
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

#ifndef DUOPAL_CONTROL__ARM_IMPEDANCE_CONTROLLER_HPP_
#define DUOPAL_CONTROL__ARM_IMPEDANCE_CONTROLLER_HPP_

#include <array>
#include <atomic>
#include <deque>
#include <mutex>
#include <memory>
#include <string>
#include <vector>

#include <Eigen/Dense>

#include "controller_interface/controller_interface.hpp"
#include "duopal_control/arm_model.hpp"
#include "duopal_control/visibility_control.h"
#include "duopal_interfaces/msg/arm_controller_state.hpp"
#include "duopal_interfaces/msg/cartesian_goal.hpp"
#include "rclcpp/subscription.hpp"
#include "rclcpp_lifecycle/node_interfaces/lifecycle_node_interface.hpp"
#include "rclcpp_lifecycle/state.hpp"
#include "realtime_tools/realtime_buffer.hpp"
#include "realtime_tools/realtime_publisher.hpp"
#include "trajectory_msgs/msg/joint_trajectory_point.hpp"

namespace duopal_control
{
using CallbackReturn = rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn;
using StateMsg = duopal_interfaces::msg::ArmControllerState;

struct JointGoal
{
  std::array<double, kNj> q{};
  double duration = 0.0;
  unsigned long seq = 0;
};

struct CartesianGoalData
{
  Eigen::Vector3d p = Eigen::Vector3d::Zero();
  Eigen::Quaterniond quat = Eigen::Quaterniond::Identity();
  double duration = 0.0;
  unsigned long seq = 0;
};

struct CartesianGains
{
  Vec6 kx, dx;
};

// Torque controller for the 7 arm joints: gravity compensation plus joint or Cartesian impedance.
class ArmImpedanceController : public controller_interface::ControllerInterface
{
public:
  DUOPAL_CONTROL_PUBLIC
  ArmImpedanceController();

  DUOPAL_CONTROL_PUBLIC
  CallbackReturn on_init() override;

  DUOPAL_CONTROL_PUBLIC
  controller_interface::InterfaceConfiguration command_interface_configuration() const override;

  DUOPAL_CONTROL_PUBLIC
  controller_interface::InterfaceConfiguration state_interface_configuration() const override;

  DUOPAL_CONTROL_PUBLIC
  CallbackReturn on_configure(const rclcpp_lifecycle::State & previous_state) override;

  DUOPAL_CONTROL_PUBLIC
  CallbackReturn on_activate(const rclcpp_lifecycle::State & previous_state) override;

  DUOPAL_CONTROL_PUBLIC
  CallbackReturn on_deactivate(const rclcpp_lifecycle::State & previous_state) override;

  DUOPAL_CONTROL_PUBLIC
  controller_interface::return_type update(
    const rclcpp::Time & time, const rclcpp::Duration & period) override;

private:
  bool fetch_description(std::string & urdf);
  void read_state(Vec7 & q, Vec7 & dq) const;
  void start_joint_goal(const JointGoal & goal);
  void start_cartesian_goal(const CartesianGoalData & goal);
  void advance(double dt);
  void joint_law(const Vec7 & q, const Vec7 & dq, Vec7 & tau);
  void cartesian_law(const Vec7 & q, const Vec7 & dq, Vec7 & tau);
  void publish(const rclcpp::Time & time, const Vec7 & q, const Vec7 & dq, const Vec7 & tau);

  std::vector<std::string> joint_names_;
  std::string mode_;
  std::string chain_root_;
  std::string chain_tip_;
  bool cartesian_ = false;

  Vec7 kp_, kd_;
  Vec6 kx_, dx_;
  CartesianGains gains_;
  realtime_tools::RealtimeBuffer<CartesianGains> gains_buf_;
  double kn_ = 0.0, dn_ = 0.0, lambda_ = 0.05;
  double min_duration_ = 0.05;
  double description_timeout_ = 30.0;
  double publish_period_ = 0.01;

  std::atomic<double> gain_scale_{1.0};
  std::atomic<bool> gravity_comp_{true};
  rclcpp::node_interfaces::OnSetParametersCallbackHandle::SharedPtr param_handle_;

  ArmModel model_;
  realtime_tools::RealtimeBuffer<ArmModel::Dynamics *> dynamics_buf_;
  std::deque<std::unique_ptr<ArmModel::Dynamics>> retired_;
  std::mutex payload_mutex_;
  double payload_mass_ = 0.0;
  Eigen::Vector3d payload_com_ = Eigen::Vector3d::Zero();
  Vec7 effort_limit_, q_lower_, q_upper_, q_rest_, gravity_;
  Mat67 jac_;

  realtime_tools::RealtimeBuffer<JointGoal> joint_goal_buf_;
  realtime_tools::RealtimeBuffer<CartesianGoalData> cart_goal_buf_;
  rclcpp::Subscription<trajectory_msgs::msg::JointTrajectoryPoint>::SharedPtr joint_sub_;
  rclcpp::Subscription<duopal_interfaces::msg::CartesianGoal>::SharedPtr cart_sub_;
  unsigned long goal_counter_ = 0;
  unsigned long last_seq_ = 0;

  // Interpolation state (updated only in update()).
  bool moving_ = false;
  double t_ = 0.0, T_ = 1.0;
  Vec7 q_start_, q_goal_, q_ref_, dq_ref_;
  Eigen::Vector3d p_start_, p_goal_, p_ref_, dp_ref_;
  Eigen::Quaterniond quat_start_, quat_ref_;
  Eigen::Vector3d rot_vec_, omega_ref_;

  std::shared_ptr<rclcpp::Publisher<StateMsg>> state_pub_;
  std::shared_ptr<realtime_tools::RealtimePublisher<StateMsg>> rt_state_pub_;
  double since_publish_ = 0.0;
  unsigned int clamp_count_ = 0;
  KDL::Frame frame_, frame_ref_;
};

}  // namespace duopal_control

#endif  // DUOPAL_CONTROL__ARM_IMPEDANCE_CONTROLLER_HPP_
