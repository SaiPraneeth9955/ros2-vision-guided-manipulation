#pragma once

#include <functional>
#include <vector>

#include "arm_core/model.hpp"

namespace arm_core
{
using Path = std::vector<JointVector>;
using StateCheck = std::function<bool(const JointVector &)>;

struct Trajectory
{
  Path path;
  std::vector<double> time;
  double length = 0.;
  double curvature_cost = 0.;
  double jerk_energy = 0.;
  JointVector peak_velocity = JointVector::Zero();
  JointVector peak_acceleration = JointVector::Zero();
};

// Collision sampling in joint infinity norm. An empty result means the baseline is invalid.
bool validate_path(const Path & path, const StateCheck & valid, double resolution = 0.025);
Trajectory time_path(const Path & path, const JointVector & velocity, const JointVector & acceleration);
Path refine(const Path & baseline, const JointVector & lower, const JointVector & upper,
  const StateCheck & valid, unsigned sweeps = 12, double resolution = 0.025);
}  // namespace arm_core
