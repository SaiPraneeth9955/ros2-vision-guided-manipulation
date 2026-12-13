#include "arm_core/trajectory.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace arm_core
{
namespace
{
constexpr double velocity_coefficient = 1.875;
constexpr double acceleration_coefficient = 5.773502691896258;
constexpr double smoothing_weight = 0.3;

bool valid_edge(const JointVector & from, const JointVector & to,
  const StateCheck & valid, double resolution)
{
  const double steps = std::ceil((to - from).lpNorm<Eigen::Infinity>() / resolution);
  if (!std::isfinite(steps) || steps > 100000.) {
    return false;
  }
  const int samples = std::max(1, static_cast<int>(steps));
  for (int i = 0; i <= samples; ++i) {
    if (!valid(from + (to - from) * (static_cast<double>(i) / samples))) {
      return false;
    }
  }
  return true;
}

JointVector bend(const Path & path, size_t index)
{
  return path[index - 1] - 2. * path[index] + path[index + 1];
}
}  // namespace

bool validate_path(const Path & path, const StateCheck & valid, double resolution)
{
  if (path.empty() || !valid || !(resolution > 0.) || !std::isfinite(resolution) ||
    !std::all_of(path.begin(), path.end(), [](const auto & q) {return q.allFinite();}))
  {
    return false;
  }
  if (!valid(path.front())) {
    return false;
  }
  for (size_t i = 1; i < path.size(); ++i) {
    if (!valid_edge(path[i - 1], path[i], valid, resolution)) {
      return false;
    }
  }
  return true;
}

Trajectory time_path(const Path & path, const JointVector & velocity, const JointVector & acceleration)
{
  if (!velocity.allFinite() || !acceleration.allFinite() ||
    (velocity.array() <= 0.).any() || (acceleration.array() <= 0.).any() ||
    path.empty() || !std::all_of(path.begin(), path.end(), [](const auto & q) {return q.allFinite();}))
  {
    throw std::invalid_argument("Invalid waypoints or trajectory limits");
  }
  Trajectory output;
  output.path = path;
  output.time.push_back(0.);
  for (size_t i = 1; i < path.size(); ++i) {
    const JointVector distance = (path[i] - path[i - 1]).cwiseAbs();
    const double velocity_time = (velocity_coefficient * distance.array() / velocity.array()).maxCoeff();
    const double acceleration_time =
      (acceleration_coefficient * distance.array() / acceleration.array()).sqrt().maxCoeff();
    const double dt = std::max({0.02, velocity_time, acceleration_time});
    output.time.push_back(output.time.back() + dt);
    output.length += distance.norm();
    output.peak_velocity = output.peak_velocity.cwiseMax(velocity_coefficient * distance / dt);
    output.peak_acceleration = output.peak_acceleration.cwiseMax(
      acceleration_coefficient * distance / (dt * dt));
    output.jerk_energy += 720. * distance.squaredNorm() / std::pow(dt, 5);
    if (i + 1 < path.size()) {
      output.curvature_cost += bend(path, i).squaredNorm();
    }
  }
  return output;
}

Path refine(const Path & baseline, const JointVector & lower, const JointVector & upper,
  const StateCheck & valid, unsigned sweeps, double resolution)
{
  if (!lower.allFinite() || !upper.allFinite() || (lower.array() > upper.array()).any() || !valid) {
    return {};
  }
  const auto feasible = [&](const JointVector & q) {
      return (q.array() >= lower.array()).all() && (q.array() <= upper.array()).all() && valid(q);
    };
  if (!validate_path(baseline, feasible, resolution)) {
    return {};
  }
  Path path = baseline;
  // Coordinate descent on squared segment lengths + squared second differences.
  for (unsigned sweep = 0; sweep < sweeps; ++sweep) {
    for (size_t i = 1; i + 1 < path.size(); ++i) {
      JointVector gradient = -2. * bend(path, i) - 4. * smoothing_weight * bend(path, i);
      double hessian = 4. + 8. * smoothing_weight;
      if (i >= 2) {
        gradient += 2. * smoothing_weight * bend(path, i - 1);
        hessian += 2. * smoothing_weight;
      }
      if (i + 2 < path.size()) {
        gradient += 2. * smoothing_weight * bend(path, i + 1);
        hessian += 2. * smoothing_weight;
      }
      for (double scale = 1.; scale >= 1. / 64.; scale *= 0.5) {
        const JointVector displacement = -scale * gradient / hessian;
        const JointVector candidate = (path[i] + displacement).cwiseMax(lower).cwiseMin(upper);
        const JointVector actual_change = candidate - path[i];
        if (gradient.dot(actual_change) + .5 * hessian * actual_change.squaredNorm() < -1e-13 &&
          valid_edge(path[i - 1], candidate, feasible, resolution) &&
          valid_edge(candidate, path[i + 1], feasible, resolution))
        {
          path[i] = candidate;
          break;
        }
      }
    }
  }
  return validate_path(path, feasible, resolution) ? path : baseline;
}
}  // namespace arm_core
