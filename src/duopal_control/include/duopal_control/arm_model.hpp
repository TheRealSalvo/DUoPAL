#ifndef DUOPAL_CONTROL__ARM_MODEL_HPP_
#define DUOPAL_CONTROL__ARM_MODEL_HPP_

#include <memory>
#include <string>
#include <vector>

#include <Eigen/Dense>
#include <kdl/chain.hpp>
#include <kdl/chaindynparam.hpp>
#include <kdl/chainfksolverpos_recursive.hpp>
#include <kdl/chainjnttojacsolver.hpp>

namespace duopal_control
{
constexpr int kNj = 7;
using Vec7 = Eigen::Matrix<double, kNj, 1>;
using Vec6 = Eigen::Matrix<double, 6, 1>;
using Mat67 = Eigen::Matrix<double, 6, kNj>;

// Kinematic and gravity model of the arm built from the URDF; all queries are allocation-free.
class ArmModel
{
public:
  bool init(
    const std::string & urdf, const std::string & root, const std::string & tip,
    const std::vector<std::string> & joints, std::string & error);

  void gravity(const Vec7 & q, Vec7 & g);
  void forward(const Vec7 & q, KDL::Frame & frame);
  void jacobian(const Vec7 & q, Mat67 & jac);

  const Vec7 & effort_limit() const {return effort_;}
  const Vec7 & lower() const {return lower_;}
  const Vec7 & upper() const {return upper_;}

private:
  KDL::Chain chain_;
  std::unique_ptr<KDL::ChainDynParam> dyn_;
  std::unique_ptr<KDL::ChainFkSolverPos_recursive> fk_;
  std::unique_ptr<KDL::ChainJntToJacSolver> jac_;
  KDL::JntArray q_, g_;
  KDL::Jacobian J_;
  Vec7 effort_, lower_, upper_;
};

}  // namespace duopal_control

#endif  // DUOPAL_CONTROL__ARM_MODEL_HPP_
