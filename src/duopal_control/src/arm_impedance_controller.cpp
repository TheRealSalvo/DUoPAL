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
#include "duopal_control/arm_impedance_controller.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <string>
#include <thread>

#include "hardware_interface/types/hardware_interface_type_values.hpp"
#include "pluginlib/class_list_macros.hpp"
#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/string.hpp"

namespace duopal_control
{
namespace
{
double quintic(double u) {return u * u * u * (10.0 + u * (-15.0 + 6.0 * u));}
double quintic_rate(double u) {return 30.0 * u * u * (1.0 - u) * (1.0 - u);}

Vec7 to_vec7(const std::vector<double> & v)
{
  return Eigen::Map<const Vec7>(v.data());
}

Eigen::Vector3d orientation_error(const Eigen::Quaterniond & ref, const Eigen::Quaterniond & cur)
{
  Eigen::Quaterniond err = ref * cur.inverse();
  err.normalize();
  if (err.w() < 0.0) {
    err.coeffs() = -err.coeffs();
  }
  const double n = err.vec().norm();
  if (n < 1e-9) {
    return 2.0 * err.vec();
  }
  return err.vec() / n * (2.0 * std::atan2(n, err.w()));
}

void to_pose(const Eigen::Vector3d & p, const Eigen::Quaterniond & q, geometry_msgs::msg::Pose & pose)
{
  pose.position.x = p.x();
  pose.position.y = p.y();
  pose.position.z = p.z();
  pose.orientation.x = q.x();
  pose.orientation.y = q.y();
  pose.orientation.z = q.z();
  pose.orientation.w = q.w();
}

Eigen::Quaterniond frame_quat(const KDL::Frame & f)
{
  double x, y, z, w;
  f.M.GetQuaternion(x, y, z, w);
  return Eigen::Quaterniond(w, x, y, z);
}

Eigen::Vector3d frame_pos(const KDL::Frame & f) {return Eigen::Vector3d(f.p.x(), f.p.y(), f.p.z());}
}  // namespace

ArmImpedanceController::ArmImpedanceController()
: controller_interface::ControllerInterface()
{
}

CallbackReturn ArmImpedanceController::on_init()
{
  try {
    auto_declare<std::vector<std::string>>(
      "joints", {"arm_1_joint", "arm_2_joint", "arm_3_joint", "arm_4_joint",
        "arm_5_joint", "arm_6_joint", "arm_7_joint"});
    auto_declare<std::string>("mode", "joint");
    auto_declare<std::string>("chain_root", "torso_lift_link");
    auto_declare<std::string>("chain_tip", "gripper_grasping_frame");
    auto_declare<std::vector<double>>("kp", {200.0, 200.0, 100.0, 100.0, 10.0, 10.0, 10.0});
    auto_declare<std::vector<double>>("kd", {20.0, 20.0, 10.0, 10.0, 1.0, 1.0, 1.0});
    auto_declare<std::vector<double>>("kx", {500.0, 500.0, 500.0, 20.0, 20.0, 20.0});
    auto_declare<std::vector<double>>("dx", {50.0, 50.0, 50.0, 2.0, 2.0, 2.0});
    auto_declare<double>("kn", 5.0);
    auto_declare<double>("dn", 1.0);
    auto_declare<double>("pinv_lambda", 0.05);
    auto_declare<double>("min_duration", 0.05);
    auto_declare<double>("gain_scale", 1.0);
    auto_declare<bool>("gravity_compensation", true);
    auto_declare<double>("payload_mass", 0.0);
    auto_declare<std::vector<double>>("payload_com", {0.0, 0.0, 0.0});
    auto_declare<double>("state_rate", 100.0);
    auto_declare<double>("description_timeout", 30.0);
  } catch (const std::exception & e) {
    fprintf(stderr, "Exception thrown during init stage with message: %s \n", e.what());
    return CallbackReturn::ERROR;
  }
  return CallbackReturn::SUCCESS;
}

bool ArmImpedanceController::fetch_description(std::string & urdf)
{
  rclcpp::NodeOptions options;
  options.start_parameter_services(false);
  options.use_global_arguments(false);
  auto helper = std::make_shared<rclcpp::Node>(
    std::string(get_node()->get_name()) + "_description_fetch", get_node()->get_namespace(),
    options);
  auto sub = helper->create_subscription<std_msgs::msg::String>(
    "robot_description", rclcpp::QoS(1).transient_local().reliable(),
    [&urdf](const std_msgs::msg::String::SharedPtr msg) {urdf = msg->data;});
  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(helper);
  const auto deadline = std::chrono::steady_clock::now() +
    std::chrono::duration<double>(description_timeout_);
  while (urdf.empty() && rclcpp::ok() && std::chrono::steady_clock::now() < deadline) {
    executor.spin_some(std::chrono::milliseconds(50));
    std::this_thread::sleep_for(std::chrono::milliseconds(20));
  }
  return !urdf.empty();
}

CallbackReturn ArmImpedanceController::on_configure(const rclcpp_lifecycle::State &)
{
  auto node = get_node();
  joint_names_ = node->get_parameter("joints").as_string_array();
  mode_ = node->get_parameter("mode").as_string();
  chain_root_ = node->get_parameter("chain_root").as_string();
  chain_tip_ = node->get_parameter("chain_tip").as_string();
  const auto kp = node->get_parameter("kp").as_double_array();
  const auto kd = node->get_parameter("kd").as_double_array();
  const auto kx = node->get_parameter("kx").as_double_array();
  const auto dx = node->get_parameter("dx").as_double_array();

  if (joint_names_.size() != static_cast<size_t>(kNj) || kp.size() != static_cast<size_t>(kNj) ||
    kd.size() != static_cast<size_t>(kNj) || kx.size() != 6 || dx.size() != 6)
  {
    RCLCPP_ERROR(node->get_logger(), "expected 7 joints, 7 kp/kd values and 6 kx/dx values");
    return CallbackReturn::FAILURE;
  }
  if (mode_ != "joint" && mode_ != "cartesian") {
    RCLCPP_ERROR(node->get_logger(), "'mode' must be 'joint' or 'cartesian'");
    return CallbackReturn::FAILURE;
  }
  cartesian_ = mode_ == "cartesian";
  kp_ = to_vec7(kp);
  kd_ = to_vec7(kd);
  gains_.kx = Eigen::Map<const Vec6>(kx.data());
  gains_.dx = Eigen::Map<const Vec6>(dx.data());
  gains_buf_.writeFromNonRT(gains_);
  kn_ = node->get_parameter("kn").as_double();
  dn_ = node->get_parameter("dn").as_double();
  lambda_ = node->get_parameter("pinv_lambda").as_double();
  min_duration_ = node->get_parameter("min_duration").as_double();
  description_timeout_ = node->get_parameter("description_timeout").as_double();
  gain_scale_ = node->get_parameter("gain_scale").as_double();
  gravity_comp_ = node->get_parameter("gravity_compensation").as_bool();
  const double rate = node->get_parameter("state_rate").as_double();
  publish_period_ = rate > 0.0 ? 1.0 / rate : 0.0;

  std::string urdf;
  if (!fetch_description(urdf)) {
    RCLCPP_ERROR(node->get_logger(), "robot_description not received");
    return CallbackReturn::FAILURE;
  }
  std::string error;
  if (!model_.init(urdf, chain_root_, chain_tip_, joint_names_, error)) {
    RCLCPP_ERROR(node->get_logger(), "model: %s", error.c_str());
    return CallbackReturn::FAILURE;
  }
  payload_mass_ = node->get_parameter("payload_mass").as_double();
  const auto com = node->get_parameter("payload_com").as_double_array();
  if (com.size() != 3) {
    RCLCPP_ERROR(node->get_logger(), "payload_com must have 3 elements");
    return CallbackReturn::FAILURE;
  }
  payload_com_ = Eigen::Vector3d(com[0], com[1], com[2]);
  retired_.clear();
  retired_.push_back(model_.make_dynamics(payload_mass_, payload_com_));
  dynamics_buf_.writeFromNonRT(retired_.back().get());
  effort_limit_ = model_.effort_limit();
  q_lower_ = model_.lower();
  q_upper_ = model_.upper();

  std::string ns = node->get_namespace();
  if (!ns.empty() && ns.front() == '/') {
    ns.erase(0, 1);
  }
  const std::string prefixed = ns.empty() ? chain_root_ : ns + "/" + chain_root_;

  if (cartesian_) {
    cart_sub_ = node->create_subscription<duopal_interfaces::msg::CartesianGoal>(
      "~/cartesian_goal", rclcpp::SystemDefaultsQoS(),
      [this, prefixed](const duopal_interfaces::msg::CartesianGoal::SharedPtr msg) {
        std::string frame = msg->pose.header.frame_id;
        if (!frame.empty() && frame.front() == '/') {
          frame.erase(0, 1);
        }
        if (frame != chain_root_ && frame != prefixed) {
          RCLCPP_WARN(get_node()->get_logger(), "goal frame '%s' is not '%s', ignored",
            frame.c_str(), chain_root_.c_str());
          return;
        }
        CartesianGoalData g;
        const auto & p = msg->pose.pose;
        g.p = Eigen::Vector3d(p.position.x, p.position.y, p.position.z);
        g.quat = Eigen::Quaterniond(p.orientation.w, p.orientation.x, p.orientation.y,
          p.orientation.z);
        if (g.quat.norm() < 1e-6) {
          RCLCPP_WARN(get_node()->get_logger(), "goal with a null quaternion, ignored");
          return;
        }
        g.quat.normalize();
        g.duration = msg->duration.sec + 1e-9 * msg->duration.nanosec;
        g.seq = ++goal_counter_;
        cart_goal_buf_.writeFromNonRT(g);
      });
  } else {
    joint_sub_ = node->create_subscription<trajectory_msgs::msg::JointTrajectoryPoint>(
      "~/joint_goal", rclcpp::SystemDefaultsQoS(),
      [this](const trajectory_msgs::msg::JointTrajectoryPoint::SharedPtr msg) {
        if (msg->positions.size() != static_cast<size_t>(kNj)) {
          RCLCPP_WARN(get_node()->get_logger(), "joint goal needs 7 positions, ignored");
          return;
        }
        JointGoal g;
        for (int i = 0; i < kNj; ++i) {
          g.q[i] = std::min(std::max(msg->positions[i], q_lower_(i)), q_upper_(i));
        }
        g.duration = msg->time_from_start.sec + 1e-9 * msg->time_from_start.nanosec;
        g.seq = ++goal_counter_;
        joint_goal_buf_.writeFromNonRT(g);
      });
  }

  param_handle_ = node->add_on_set_parameters_callback(
    [this](const std::vector<rclcpp::Parameter> & params) {
      rcl_interfaces::msg::SetParametersResult result;
      result.successful = true;
      CartesianGains gains = gains_;
      bool new_gains = false;
      for (const auto & p : params) {
        if (p.get_name() == "gain_scale") {
          if (p.get_type() == rclcpp::ParameterType::PARAMETER_DOUBLE) {
            gain_scale_ = p.as_double();
          } else if (p.get_type() == rclcpp::ParameterType::PARAMETER_INTEGER) {
            gain_scale_ = static_cast<double>(p.as_int());
          } else {
            result.successful = false;
            result.reason = "gain_scale must be a number";
          }
        } else if (p.get_name() == "gravity_compensation") {
          if (p.get_type() == rclcpp::ParameterType::PARAMETER_BOOL) {
            gravity_comp_ = p.as_bool();
          } else {
            result.successful = false;
            result.reason = "gravity_compensation must be a bool";
          }
        } else if (p.get_name() == "kx" || p.get_name() == "dx") {
          std::vector<double> v;
          if (p.get_type() == rclcpp::ParameterType::PARAMETER_DOUBLE_ARRAY) {
            v = p.as_double_array();
          }
          if (v.size() != 6 || std::any_of(v.begin(), v.end(),
            [](double x) {return !std::isfinite(x) || x < 0.0;}))
          {
            result.successful = false;
            result.reason = p.get_name() + " must be 6 non-negative numbers";
            continue;
          }
          (p.get_name() == "kx" ? gains.kx : gains.dx) = Eigen::Map<const Vec6>(v.data());
          new_gains = true;
        } else if (p.get_name() == "payload_mass" || p.get_name() == "payload_com") {
          double mass = 0.0;
          std::vector<double> com;
          {
            std::lock_guard<std::mutex> lock(payload_mutex_);
            mass = payload_mass_;
            com = {payload_com_.x(), payload_com_.y(), payload_com_.z()};
          }
          if (p.get_name() == "payload_mass") {
            if (p.get_type() == rclcpp::ParameterType::PARAMETER_DOUBLE) {
              mass = p.as_double();
            } else if (p.get_type() == rclcpp::ParameterType::PARAMETER_INTEGER) {
              mass = static_cast<double>(p.as_int());
            } else {
              result.successful = false;
              result.reason = "payload_mass must be a number";
              continue;
            }
            if (mass < 0.0) {
              result.successful = false;
              result.reason = "payload_mass must be non-negative";
              continue;
            }
          } else {
            if (p.get_type() != rclcpp::ParameterType::PARAMETER_DOUBLE_ARRAY ||
              p.as_double_array().size() != 3)
            {
              result.successful = false;
              result.reason = "payload_com must be a double array of 3 elements";
              continue;
            }
            com = p.as_double_array();
          }
          const Eigen::Vector3d c(com[0], com[1], com[2]);
          auto dynamics = model_.make_dynamics(mass, c);
          std::lock_guard<std::mutex> lock(payload_mutex_);
          payload_mass_ = mass;
          payload_com_ = c;
          dynamics_buf_.writeFromNonRT(dynamics.get());
          retired_.push_back(std::move(dynamics));
          while (retired_.size() > 16) {
            retired_.pop_front();
          }
        }
      }
      if (new_gains && result.successful) {
        gains_ = gains;
        gains_buf_.writeFromNonRT(gains_);
      }
      return result;
    });

  state_pub_ = node->create_publisher<StateMsg>("~/state", rclcpp::SystemDefaultsQoS());
  rt_state_pub_ = std::make_shared<realtime_tools::RealtimePublisher<StateMsg>>(state_pub_);
  rt_state_pub_->lock();
  auto & msg = rt_state_pub_->msg_;
  msg.header.frame_id = chain_root_;
  msg.mode = mode_;
  msg.q.resize(kNj);
  msg.dq.resize(kNj);
  msg.q_ref.resize(kNj);
  msg.tau.resize(kNj);
  rt_state_pub_->unlock();

  RCLCPP_INFO(node->get_logger(), "configured in '%s' mode, chain %s -> %s", mode_.c_str(),
    chain_root_.c_str(), chain_tip_.c_str());
  return CallbackReturn::SUCCESS;
}

controller_interface::InterfaceConfiguration
ArmImpedanceController::command_interface_configuration() const
{
  controller_interface::InterfaceConfiguration conf;
  conf.type = controller_interface::interface_configuration_type::INDIVIDUAL;
  conf.names.reserve(joint_names_.size());
  for (const auto & joint_name : joint_names_) {
    conf.names.push_back(joint_name + "/" + hardware_interface::HW_IF_EFFORT);
  }
  return conf;
}

controller_interface::InterfaceConfiguration
ArmImpedanceController::state_interface_configuration() const
{
  controller_interface::InterfaceConfiguration conf;
  conf.type = controller_interface::interface_configuration_type::INDIVIDUAL;
  conf.names.reserve(joint_names_.size() * 2);
  for (const auto & joint_name : joint_names_) {
    conf.names.push_back(joint_name + "/" + hardware_interface::HW_IF_POSITION);
    conf.names.push_back(joint_name + "/" + hardware_interface::HW_IF_VELOCITY);
  }
  return conf;
}

void ArmImpedanceController::read_state(Vec7 & q, Vec7 & dq) const
{
  for (int i = 0; i < kNj; ++i) {
    q(i) = state_interfaces_[2 * i].get_value();
    dq(i) = state_interfaces_[2 * i + 1].get_value();
  }
}

CallbackReturn ArmImpedanceController::on_activate(const rclcpp_lifecycle::State &)
{
  if (command_interfaces_.size() != static_cast<size_t>(kNj) ||
    state_interfaces_.size() != static_cast<size_t>(2 * kNj))
  {
    RCLCPP_ERROR(get_node()->get_logger(), "unexpected number of claimed interfaces");
    return CallbackReturn::ERROR;
  }
  Vec7 q, dq;
  read_state(q, dq);
  RCLCPP_INFO(get_node()->get_logger(), "activated, max |q| = %.4f rad", q.cwiseAbs().maxCoeff());
  q_ref_ = q;
  dq_ref_.setZero();
  q_rest_ = q;
  model_.forward(q, frame_);
  p_ref_ = frame_pos(frame_);
  quat_ref_ = frame_quat(frame_);
  dp_ref_.setZero();
  omega_ref_.setZero();
  moving_ = false;
  last_seq_ = cartesian_ ? cart_goal_buf_.readFromNonRT()->seq : joint_goal_buf_.readFromNonRT()->seq;
  clamp_count_ = 0;
  since_publish_ = 0.0;
  return CallbackReturn::SUCCESS;
}

CallbackReturn ArmImpedanceController::on_deactivate(const rclcpp_lifecycle::State &)
{
  for (auto & command : command_interfaces_) {
    command.set_value(0.0);
  }
  return CallbackReturn::SUCCESS;
}

void ArmImpedanceController::start_joint_goal(const JointGoal & goal)
{
  q_start_ = q_ref_;
  q_goal_ = Eigen::Map<const Vec7>(goal.q.data());
  T_ = std::max(goal.duration, min_duration_);
  t_ = 0.0;
  moving_ = true;
}

void ArmImpedanceController::start_cartesian_goal(const CartesianGoalData & goal)
{
  p_start_ = p_ref_;
  quat_start_ = quat_ref_;
  p_goal_ = goal.p;
  Eigen::Quaterniond delta = goal.quat * quat_ref_.inverse();
  delta.normalize();
  if (delta.w() < 0.0) {
    delta.coeffs() = -delta.coeffs();
  }
  const double n = delta.vec().norm();
  rot_vec_ = n < 1e-9 ? Eigen::Vector3d(2.0 * delta.vec()) :
    Eigen::Vector3d(delta.vec() / n * (2.0 * std::atan2(n, delta.w())));
  T_ = std::max(goal.duration, min_duration_);
  t_ = 0.0;
  moving_ = true;
}

void ArmImpedanceController::advance(double dt)
{
  if (!moving_) {
    return;
  }
  t_ += dt;
  const double u = std::min(t_ / T_, 1.0);
  const double s = quintic(u);
  const double ds = quintic_rate(u) / T_;
  if (cartesian_) {
    p_ref_ = p_start_ + s * (p_goal_ - p_start_);
    dp_ref_ = ds * (p_goal_ - p_start_);
    const double angle = rot_vec_.norm();
    if (angle > 1e-9) {
      quat_ref_ = Eigen::Quaterniond(Eigen::AngleAxisd(s * angle, rot_vec_ / angle)) * quat_start_;
    } else {
      quat_ref_ = quat_start_;
    }
    omega_ref_ = ds * rot_vec_;
  } else {
    q_ref_ = q_start_ + s * (q_goal_ - q_start_);
    dq_ref_ = ds * (q_goal_ - q_start_);
  }
  if (u >= 1.0) {
    moving_ = false;
    dq_ref_.setZero();
    dp_ref_.setZero();
    omega_ref_.setZero();
  }
}

void ArmImpedanceController::joint_law(const Vec7 & q, const Vec7 & dq, Vec7 & tau)
{
  tau.setZero();
  if (gravity_comp_) {
    model_.gravity(q, gravity_);
    tau = gravity_;
  }
  const Vec7 spring = kp_.cwiseProduct(q_ref_ - q) + kd_.cwiseProduct(dq_ref_ - dq);
  tau += gain_scale_ * spring;
}

void ArmImpedanceController::cartesian_law(const Vec7 & q, const Vec7 & dq, Vec7 & tau)
{
  model_.forward(q, frame_);
  model_.jacobian(q, jac_);
  Vec6 e;
  e.head<3>() = p_ref_ - frame_pos(frame_);
  e.tail<3>() = orientation_error(quat_ref_, frame_quat(frame_));
  const Vec6 v = jac_ * dq;
  Vec6 v_ref;
  v_ref << dp_ref_, omega_ref_;
  const Vec6 wrench = kx_.cwiseProduct(e) + dx_.cwiseProduct(v_ref - v);

  Eigen::Matrix<double, 6, 6> A = jac_ * jac_.transpose();
  A.diagonal().array() += lambda_ * lambda_;
  const Mat67 X = A.ldlt().solve(jac_);
  const Eigen::Matrix<double, kNj, kNj> N =
    Eigen::Matrix<double, kNj, kNj>::Identity() - jac_.transpose() * X;
  const Vec7 posture = kn_ * (q_rest_ - q) - dn_ * dq;

  tau.setZero();
  if (gravity_comp_) {
    model_.gravity(q, gravity_);
    tau = gravity_;
  }
  tau += gain_scale_ * (jac_.transpose() * wrench + N * posture);
}

controller_interface::return_type ArmImpedanceController::update(
  const rclcpp::Time & time, const rclcpp::Duration & period)
{
  Vec7 q, dq, tau;
  read_state(q, dq);
  model_.use_dynamics(*dynamics_buf_.readFromRT());
  const auto * gains = gains_buf_.readFromRT();
  kx_ = gains->kx;
  dx_ = gains->dx;

  if (cartesian_) {
    const auto * goal = cart_goal_buf_.readFromRT();
    if (goal->seq != last_seq_) {
      last_seq_ = goal->seq;
      start_cartesian_goal(*goal);
    }
  } else {
    const auto * goal = joint_goal_buf_.readFromRT();
    if (goal->seq != last_seq_) {
      last_seq_ = goal->seq;
      start_joint_goal(*goal);
    }
  }
  advance(period.seconds());

  if (cartesian_) {
    cartesian_law(q, dq, tau);
  } else {
    joint_law(q, dq, tau);
  }

  for (int i = 0; i < kNj; ++i) {
    if (!std::isfinite(tau(i))) {
      tau(i) = 0.0;
    }
    if (std::abs(tau(i)) > effort_limit_(i)) {
      tau(i) = std::copysign(effort_limit_(i), tau(i));
      ++clamp_count_;
    }
    command_interfaces_[i].set_value(tau(i));
  }

  since_publish_ += period.seconds();
  if (publish_period_ > 0.0 && since_publish_ >= publish_period_) {
    since_publish_ = 0.0;
    publish(time, q, dq, tau);
  }
  return controller_interface::return_type::OK;
}

void ArmImpedanceController::publish(
  const rclcpp::Time & time, const Vec7 & q, const Vec7 & dq, const Vec7 & tau)
{
  if (!rt_state_pub_->trylock()) {
    return;
  }
  auto & msg = rt_state_pub_->msg_;
  msg.header.stamp = time;
  model_.forward(q, frame_);
  to_pose(frame_pos(frame_), frame_quat(frame_), msg.ee_pose);
  if (cartesian_) {
    to_pose(p_ref_, quat_ref_, msg.ee_pose_ref);
  } else {
    model_.forward(q_ref_, frame_ref_);
    to_pose(frame_pos(frame_ref_), frame_quat(frame_ref_), msg.ee_pose_ref);
  }
  for (int i = 0; i < kNj; ++i) {
    msg.q[i] = q(i);
    msg.dq[i] = dq(i);
    msg.q_ref[i] = q_ref_(i);
    msg.tau[i] = tau(i);
  }
  msg.clamp_count = clamp_count_;
  rt_state_pub_->unlockAndPublish();
}

}  // namespace duopal_control

PLUGINLIB_EXPORT_CLASS(
  duopal_control::ArmImpedanceController, controller_interface::ControllerInterface)
