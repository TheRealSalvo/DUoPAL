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

  dyn_ = std::make_unique<KDL::ChainDynParam>(chain_, KDL::Vector(0.0, 0.0, -9.81));
  fk_ = std::make_unique<KDL::ChainFkSolverPos_recursive>(chain_);
  jac_ = std::make_unique<KDL::ChainJntToJacSolver>(chain_);
  q_ = KDL::JntArray(kNj);
  g_ = KDL::JntArray(kNj);
  J_ = KDL::Jacobian(kNj);
  return true;
}

void ArmModel::gravity(const Vec7 & q, Vec7 & g)
{
  q_.data = q;
  dyn_->JntToGravity(q_, g_);
  g = g_.data;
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
