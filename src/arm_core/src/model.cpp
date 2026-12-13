#include "arm_core/model.hpp"

#include <algorithm>
#include <stdexcept>
#include <vector>

#include <Eigen/Cholesky>
#include <Eigen/SVD>
#include <kdl/chaindynparam.hpp>
#include <kdl_parser/kdl_parser.hpp>
#include <urdf/model.h>

namespace arm_core
{
namespace
{
Eigen::Isometry3d transform(const urdf::Pose & pose)
{
  Eigen::Isometry3d result = Eigen::Isometry3d::Identity();
  result.linear() = Eigen::Quaterniond(
    pose.rotation.w, pose.rotation.x, pose.rotation.y, pose.rotation.z).toRotationMatrix();
  result.translation() << pose.position.x, pose.position.y, pose.position.z;
  return result;
}
}  // namespace

Eigen::Vector3d rotation_error(const Eigen::Matrix3d & target, const Eigen::Matrix3d & actual)
{
  const Eigen::AngleAxisd axis_angle(target * actual.transpose());
  return axis_angle.axis() * axis_angle.angle();
}

Model::Model(const std::string & xml, const std::string & base, const std::string & tip)
: urdf_(xml), base_(base), tip_(tip)
{
  urdf::Model robot;
  if (!robot.initString(xml)) {
    throw std::invalid_argument("Invalid URDF");
  }
  std::vector<urdf::JointConstSharedPtr> path;
  auto link = robot.getLink(tip);
  while (link && link->name != base && link->parent_joint) {
    path.push_back(link->parent_joint);
    link = robot.getLink(link->parent_joint->parent_link_name);
  }
  if (!link || link->name != base) {
    throw std::invalid_argument("Tip is not a descendant of base");
  }

  Eigen::Isometry3d fixed = Eigen::Isometry3d::Identity();
  size_t i = 0;
  for (auto it = path.rbegin(); it != path.rend(); ++it) {
    const auto & joint = **it;
    fixed = fixed * transform(joint.parent_to_joint_origin_transform);
    if (joint.type == urdf::Joint::FIXED) {
      continue;
    }
    if (i == names_.size() || joint.type != urdf::Joint::REVOLUTE || !joint.limits ||
      joint.mimic || !(joint.limits->lower < joint.limits->upper) ||
      !(joint.limits->velocity > 0) || !(joint.limits->effort > 0))
    {
      throw std::invalid_argument("Expected six bounded independent revolute joints");
    }
    names_[i] = joint.name;
    origins_[i] = fixed;
    fixed.setIdentity();
    axes_[i] = Eigen::Vector3d(joint.axis.x, joint.axis.y, joint.axis.z);
    if (!axes_[i].allFinite() || axes_[i].norm() < 1e-12) {
      throw std::invalid_argument("Invalid joint axis");
    }
    axes_[i].normalize();
    lower_[i] = joint.limits->lower;
    upper_[i] = joint.limits->upper;
    velocity_[i] = joint.limits->velocity;
    effort_[i++] = joint.limits->effort;
  }
  if (i != names_.size()) {
    throw std::invalid_argument("Expected six revolute joints in base-to-tip chain");
  }
  tool_ = fixed;
}

bool Model::within_limits(const JointVector & position) const
{
  return position.allFinite() && (position.array() >= lower_.array()).all() &&
         (position.array() <= upper_.array()).all();
}

Model::ChainState Model::evaluate(const JointVector & position) const
{
  if (!position.allFinite()) {
    throw std::invalid_argument("Nonfinite joint positions");
  }
  ChainState state;
  auto pose = Eigen::Isometry3d::Identity();
  for (size_t i = 0; i < names_.size(); ++i) {
    pose = pose * origins_[i];
    state.origins[i] = pose.translation();
    state.axes[i] = pose.linear() * axes_[i];
    pose.rotate(Eigen::AngleAxisd(position[i], axes_[i]));
  }
  state.tip = pose * tool_;
  return state;
}

Eigen::Isometry3d Model::forward(const JointVector & position) const
{
  return evaluate(position).tip;
}

JointMatrix Model::jacobian(const JointVector & position) const
{
  const auto state = evaluate(position);
  JointMatrix result;
  for (size_t i = 0; i < names_.size(); ++i) {
    result.block<3, 1>(0, i) = state.axes[i].cross(state.tip.translation() - state.origins[i]);
    result.block<3, 1>(3, i) = state.axes[i];
  }
  return result;
}

double Model::smallest_singular_value(const JointVector & position) const
{
  return jacobian(position).jacobiSvd().singularValues().minCoeff();
}

std::optional<IkResult> Model::inverse(const Eigen::Isometry3d & target, JointVector q,
  unsigned iterations, double translation_tolerance, double rotation_tolerance) const
{
  if (!q.allFinite() || !target.matrix().allFinite() ||
    !(target.linear().transpose() * target.linear()).isIdentity(1e-8) ||
    std::abs(target.linear().determinant() - 1.) > 1e-8 ||
    !(translation_tolerance > 0) || !(rotation_tolerance > 0))
  {
    return std::nullopt;
  }
  q = q.cwiseMax(lower_).cwiseMin(upper_);
  const auto residual = [&](const JointVector & position) {
      const auto actual = forward(position);
      JointVector error;
      error << target.translation() - actual.translation(),
        rotation_error(target.linear(), actual.linear());
      return error;
    };
  for (unsigned i = 0; i <= iterations; ++i) {
    const JointVector error = residual(q);
    if (error.head<3>().norm() <= translation_tolerance &&
      error.tail<3>().norm() <= rotation_tolerance)
    {
      return IkResult{q, i, error.head<3>().norm(), error.tail<3>().norm()};
    }
    const JointMatrix j = jacobian(q);
    const double damping = std::clamp(0.025 - j.jacobiSvd().singularValues().minCoeff(),
      0.001, 0.025);
    const JointMatrix lhs = j * j.transpose() + damping * damping * JointMatrix::Identity();
    JointVector step = j.transpose() * lhs.ldlt().solve(error);
    step *= std::min(1., 0.25 / std::max(step.norm(), 1e-12));
    bool improved = false;
    for (double scale = 1.; scale >= 1. / 128.; scale *= .5) {
      const JointVector candidate = (q + scale * step).cwiseMax(lower_).cwiseMin(upper_);
      if (residual(candidate).squaredNorm() < error.squaredNorm() - 1e-15) {
        q = candidate;
        improved = true;
        break;
      }
    }
    if (!improved) {
      break;
    }
  }
  return std::nullopt;
}

Dynamics Model::dynamics(const JointVector & position, const JointVector & velocity,
  const JointVector & acceleration) const
{
  if (!position.allFinite() || !velocity.allFinite() || !acceleration.allFinite()) {
    throw std::invalid_argument("Nonfinite dynamics inputs");
  }
  KDL::Tree tree;
  KDL::Chain chain;
  if (!kdl_parser::treeFromString(urdf_, tree) || !tree.getChain(base_, tip_, chain)) {
    throw std::runtime_error("Could not load KDL dynamics chain");
  }
  KDL::ChainDynParam solver(chain, KDL::Vector(0., 0., -9.81));
  KDL::JntArray q(6), dq(6), coriolis(6), gravity(6);
  KDL::JntSpaceInertiaMatrix mass(6);
  q.data = position;
  dq.data = velocity;
  if (solver.JntToMass(q, mass) || solver.JntToCoriolis(q, dq, coriolis) ||
    solver.JntToGravity(q, gravity))
  {
    throw std::runtime_error("KDL dynamics calculation failed");
  }
  return {mass.data, coriolis.data, gravity.data,
    mass.data * acceleration + coriolis.data + gravity.data};
}
}  // namespace arm_core
