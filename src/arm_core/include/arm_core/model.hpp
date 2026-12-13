#pragma once

#include <array>
#include <optional>
#include <string>

#include <Eigen/Geometry>

namespace arm_core
{
using JointVector = Eigen::Matrix<double, 6, 1>;
using JointMatrix = Eigen::Matrix<double, 6, 6>;

Eigen::Vector3d rotation_error(const Eigen::Matrix3d & target, const Eigen::Matrix3d & actual);

struct IkResult
{
  JointVector position;
  unsigned iterations;
  double position_error;
  double orientation_error;
};

struct Dynamics
{
  JointMatrix mass;
  JointVector coriolis;
  JointVector gravity;
  JointVector effort;
};

class Model
{
public:
  explicit Model(const std::string & urdf, const std::string & base = "base_link",
    const std::string & tip = "tool");

  bool within_limits(const JointVector & position) const;
  Eigen::Isometry3d forward(const JointVector & position) const;
  JointMatrix jacobian(const JointVector & position) const;
  double smallest_singular_value(const JointVector & position) const;
  std::optional<IkResult> inverse(const Eigen::Isometry3d & target, JointVector seed,
    unsigned iterations = 180, double translation_tolerance = 1e-4,
    double rotation_tolerance = 2e-4) const;
  Dynamics dynamics(const JointVector & position, const JointVector & velocity,
    const JointVector & acceleration) const;

  const auto & names() const { return names_; }
  const auto & lower() const { return lower_; }
  const auto & upper() const { return upper_; }
  const auto & velocity_limits() const { return velocity_; }
  const auto & effort_limits() const { return effort_; }

private:
  struct ChainState
  {
    std::array<Eigen::Vector3d, 6> origins, axes;
    Eigen::Isometry3d tip;
  };
  ChainState evaluate(const JointVector & position) const;

  std::string urdf_, base_, tip_;
  std::array<std::string, 6> names_;
  std::array<Eigen::Isometry3d, 6> origins_;
  std::array<Eigen::Vector3d, 6> axes_;
  Eigen::Isometry3d tool_;
  JointVector lower_, upper_, velocity_, effort_;
};
}  // namespace arm_core
