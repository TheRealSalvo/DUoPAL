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

  struct Dynamics
  {
    KDL::Chain chain;
    std::unique_ptr<KDL::ChainDynParam> dyn;
    KDL::JntArray q, g;
  };

  // Allocates; call outside the realtime loop. The payload is a point mass at com in the tip frame.
  std::unique_ptr<Dynamics> make_dynamics(double mass, const Eigen::Vector3d & com) const;
  void use_dynamics(Dynamics * dynamics) {active_ = dynamics;}

  void gravity(const Vec7 & q, Vec7 & g);
  void forward(const Vec7 & q, KDL::Frame & frame);
  void jacobian(const Vec7 & q, Mat67 & jac);

  Dynamics * nominal() {return nominal_.get();}
  const Vec7 & effort_limit() const {return effort_;}
  const Vec7 & lower() const {return lower_;}
  const Vec7 & upper() const {return upper_;}

private:
  KDL::Chain chain_;
  KDL::RigidBodyInertia tip_inertia_;
  std::unique_ptr<Dynamics> nominal_;
  Dynamics * active_ = nullptr;
  std::unique_ptr<KDL::ChainFkSolverPos_recursive> fk_;
  std::unique_ptr<KDL::ChainJntToJacSolver> jac_;
  KDL::JntArray q_;
  KDL::Jacobian J_;
  Vec7 effort_, lower_, upper_;
};

}  // namespace duopal_control

#endif  // DUOPAL_CONTROL__ARM_MODEL_HPP_
