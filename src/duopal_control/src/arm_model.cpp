#include "duopal_control/arm_model.hpp"

#include <urdf/model.h>
#include <kdl_parser/kdl_parser.hpp>

namespace duopal_control
{
bool ArmModel::init(
  const std::string & urdf, const std::string & root, const std::string & tip,
  const std::vector<std::string> & joints, std::string & error)
{
  KDL::Tree tree;
  if (!kdl_parser::treeFromString(urdf, tree)) {
    error = "cannot build the KDL tree from the robot description";
    return false;
  }
  if (!tree.getChain(root, tip, chain_)) {
    error = "no chain from '" + root + "' to '" + tip + "'";
    return false;
  }
  std::vector<std::string> names;
  for (const auto & seg : chain_.segments) {
    if (seg.getJoint().getType() != KDL::Joint::None) {
      names.push_back(seg.getJoint().getName());
    }
  }
  if (names != joints) {
    error = "chain joints differ from the 'joints' parameter";
    return false;
  }
  if (chain_.getNrOfJoints() != static_cast<unsigned int>(kNj)) {
    error = "the chain must have exactly 7 joints";
    return false;
  }

  urdf::Model model;
  if (!model.initString(urdf)) {
    error = "cannot parse the robot description";
    return false;
  }
  for (int i = 0; i < kNj; ++i) {
    auto joint = model.getJoint(joints[i]);
    if (!joint || !joint->limits) {
      error = "no limits for joint '" + joints[i] + "'";
      return false;
    }
    effort_(i) = joint->limits->effort;
    lower_(i) = joint->limits->lower;
    upper_(i) = joint->limits->upper;
  }

  tip_inertia_ = chain_.segments.back().getInertia();
  for (const auto & finger : {"gripper_left_finger_link", "gripper_right_finger_link"}) {
    const auto it = tree.getSegment(finger);
    if (it == tree.getSegments().end()) {
      continue;
    }
    KDL::Chain to_finger;
    if (!tree.getChain(tip, finger, to_finger)) {
      error = std::string("no chain from '") + tip + "' to '" + finger + "'";
      return false;
    }
    KDL::ChainFkSolverPos_recursive fk(to_finger);
    KDL::JntArray zero(to_finger.getNrOfJoints());
    KDL::Frame tip_to_finger;
    fk.JntToCart(zero, tip_to_finger);
    tip_inertia_ = tip_inertia_ + tip_to_finger * it->second.segment.getInertia();
  }
  nominal_ = make_dynamics(0.0, Eigen::Vector3d::Zero());
  active_ = nominal_.get();
  fk_ = std::make_unique<KDL::ChainFkSolverPos_recursive>(chain_);
  jac_ = std::make_unique<KDL::ChainJntToJacSolver>(chain_);
  q_ = KDL::JntArray(kNj);
  J_ = KDL::Jacobian(kNj);
  return true;
}

std::unique_ptr<ArmModel::Dynamics> ArmModel::make_dynamics(
  double mass, const Eigen::Vector3d & com) const
{
  auto d = std::make_unique<Dynamics>();
  KDL::RigidBodyInertia inertia = tip_inertia_;
  if (mass > 0.0) {
    inertia = inertia + KDL::RigidBodyInertia(mass, KDL::Vector(com.x(), com.y(), com.z()));
  }
  for (size_t i = 0; i + 1 < chain_.segments.size(); ++i) {
    d->chain.addSegment(chain_.segments[i]);
  }
  const auto & last = chain_.segments.back();
  d->chain.addSegment(
    KDL::Segment(last.getName(), last.getJoint(), last.getFrameToTip(), inertia));
  d->dyn = std::make_unique<KDL::ChainDynParam>(d->chain, KDL::Vector(0.0, 0.0, -9.81));
  d->q = KDL::JntArray(kNj);
  d->g = KDL::JntArray(kNj);
  return d;
}

void ArmModel::gravity(const Vec7 & q, Vec7 & g)
{
  active_->q.data = q;
  active_->dyn->JntToGravity(active_->q, active_->g);
  g = active_->g.data;
}

void ArmModel::forward(const Vec7 & q, KDL::Frame & frame)
{
  q_.data = q;
  fk_->JntToCart(q_, frame);
}

void ArmModel::jacobian(const Vec7 & q, Mat67 & jac)
{
  q_.data = q;
  jac_->JntToJac(q_, J_);
  jac = J_.data;
}

}  // namespace duopal_control
