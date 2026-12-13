#include <chrono>
#include <functional>
#include <memory>
#include <string>

#include "behaviortree_cpp_v3/bt_factory.h"
#include "behaviortree_cpp_v3/condition_node.h"
#include "duopal_interfaces/action/back_off.hpp"
#include "duopal_interfaces/action/keep_right.hpp"
#include "duopal_interfaces/action/yield.hpp"
#include "duopal_interfaces/msg/traffic_flags.hpp"
#include "nav2_behavior_tree/bt_action_node.hpp"
#include "rclcpp/rclcpp.hpp"

namespace duopal_nav_plugins
{

using Flags = duopal_interfaces::msg::TrafficFlags;
using Predicate = std::function<bool (const Flags &)>;

// SUCCESS while the latest traffic flags satisfy the predicate.
class TrafficCondition : public BT::ConditionNode
{
public:
  TrafficCondition(
    const std::string & name, const BT::NodeConfiguration & config, Predicate predicate)
  : BT::ConditionNode(name, config), predicate_(predicate)
  {
    node_ = config.blackboard->get<rclcpp::Node::SharedPtr>("node");
    group_ = node_->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive, false);
    executor_.add_callback_group(group_, node_->get_node_base_interface());
    rclcpp::SubscriptionOptions options;
    options.callback_group = group_;
    subscription_ = node_->create_subscription<Flags>(
      "traffic/flags", rclcpp::QoS(1),
      [this](Flags::SharedPtr msg) {
        flags_ = msg;
        received_ = std::chrono::steady_clock::now();
      }, options);
  }

  static BT::PortsList providedPorts() {return {};}

  BT::NodeStatus tick() override
  {
    executor_.spin_some();
    // Flags of a stopped publisher are ignored.
    const bool fresh = flags_ &&
      std::chrono::steady_clock::now() - received_ < std::chrono::seconds(2);
    return fresh && predicate_(*flags_) ? BT::NodeStatus::SUCCESS : BT::NodeStatus::FAILURE;
  }

private:
  Predicate predicate_;
  rclcpp::Node::SharedPtr node_;
  rclcpp::CallbackGroup::SharedPtr group_;
  rclcpp::executors::SingleThreadedExecutor executor_;
  rclcpp::Subscription<Flags>::SharedPtr subscription_;
  Flags::SharedPtr flags_;
  std::chrono::steady_clock::time_point received_;
};

class YieldAction : public nav2_behavior_tree::BtActionNode<duopal_interfaces::action::Yield>
{
public:
  using BtActionNode::BtActionNode;

  static BT::PortsList providedPorts()
  {
    return providedBasicPorts({BT::InputPort<double>("timeout", 60.0, "Longest wait [s]")});
  }

  void on_tick() override {getInput("timeout", goal_.timeout);}
};

class KeepRightAction
  : public nav2_behavior_tree::BtActionNode<duopal_interfaces::action::KeepRight>
{
public:
  using BtActionNode::BtActionNode;

  static BT::PortsList providedPorts()
  {
    return providedBasicPorts(
      {BT::InputPort<double>("offset", 0.4, "Shift to the right [m]"),
        BT::InputPort<double>("speed", 0.2, "Strafing speed [m/s]")});
  }

  void on_tick() override
  {
    getInput("offset", goal_.offset);
    getInput("speed", goal_.speed);
  }
};

class BackOffAction
  : public nav2_behavior_tree::BtActionNode<duopal_interfaces::action::BackOff>
{
public:
  using BtActionNode::BtActionNode;

  static BT::PortsList providedPorts()
  {
    return providedBasicPorts(
      {BT::InputPort<double>("distance", 0.5, "Distance to move away [m]"),
        BT::InputPort<double>("speed", 0.1, "Speed [m/s]")});
  }

  void on_tick() override
  {
    getInput("distance", goal_.distance);
    getInput("speed", goal_.speed);
  }
};

void registerCondition(BT::BehaviorTreeFactory & factory, const std::string & id, Predicate predicate)
{
  factory.registerBuilder<TrafficCondition>(
    id, [predicate](const std::string & name, const BT::NodeConfiguration & config) {
      return std::make_unique<TrafficCondition>(name, config, predicate);
    });
}

template<class Node>
void registerAction(
  BT::BehaviorTreeFactory & factory, const std::string & id, const std::string & action)
{
  factory.registerBuilder<Node>(
    id, [action](const std::string & name, const BT::NodeConfiguration & config) {
      return std::make_unique<Node>(name, action, config);
    });
}

}  // namespace duopal_nav_plugins

BT_REGISTER_NODES(factory)
{
  using duopal_nav_plugins::Flags;
  duopal_nav_plugins::registerCondition(
    factory, "IsYieldRequired",
    [](const Flags & f) {return f.yield_right || f.corridor_occupied || f.slot_conflict;});
  duopal_nav_plugins::registerCondition(
    factory, "IsHeadOn", [](const Flags & f) {return f.head_on;});
  duopal_nav_plugins::registerCondition(
    factory, "IsTrafficEstop", [](const Flags & f) {return f.estop;});
  duopal_nav_plugins::registerCondition(
    factory, "IsBackOffRequired", [](const Flags & f) {return f.back_off;});
  duopal_nav_plugins::registerAction<duopal_nav_plugins::BackOffAction>(
    factory, "BackOff", "back_off");
  duopal_nav_plugins::registerAction<duopal_nav_plugins::YieldAction>(factory, "Yield", "yield");
  duopal_nav_plugins::registerAction<duopal_nav_plugins::KeepRightAction>(
    factory, "KeepRight", "keep_right");
}
