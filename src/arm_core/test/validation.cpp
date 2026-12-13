#include <chrono>
#include <cmath>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <limits>
#include <random>
#include <stdexcept>

#include <Eigen/Cholesky>
#include <kdl/chainfksolverpos_recursive.hpp>
#include <kdl/chainiksolverpos_lma.hpp>
#include <kdl_parser/kdl_parser.hpp>

#include "arm_core/model.hpp"
#include "arm_core/trajectory.hpp"

using arm_core::JointVector;
using Clock = std::chrono::steady_clock;

void check(bool condition, const char * message)
{
  if (!condition) {
    throw std::runtime_error(message);
  }
}

int main(int argc, char ** argv)
try {
  check(argc == 3, "usage: arm_core_validation URDF output.csv");
  std::ifstream input(argv[1]);
  const std::string xml{std::istreambuf_iterator<char>(input), {}};
  const arm_core::Model model(xml);
  std::ofstream csv(argv[2]);
  check(csv.good(), "could not open benchmark output");
  csv << std::setprecision(12);
  csv << "trial,seed_kind,fk_m,fk_rad,jacobian_max_abs,ik_ok,position_m,orientation_rad,"
         "iterations,ik_us,kdl_lma_ok,min_sigma,gravity_peak_nm,dynamic_peak_nm,effort_ratio\n";
  KDL::Tree tree;
  KDL::Chain chain;
  check(kdl_parser::treeFromString(xml, tree) && tree.getChain("base_link", "tool", chain), "KDL chain");
  KDL::ChainFkSolverPos_recursive reference(chain);
  KDL::ChainIkSolverPos_LMA reference_ik(chain);
  const JointVector zero = JointVector::Zero();
  const Eigen::Vector3d expected_zero(.734, 0., .46);
  check((model.forward(zero).translation() - expected_zero).norm() < 1e-12, "home geometry");
  check(model.forward(zero).linear().isIdentity(1e-12), "home orientation");
  check(model.smallest_singular_value(zero) < 1e-10, "straight-arm singularity");
  JointVector invalid = zero;
  invalid[0] = std::numeric_limits<double>::quiet_NaN();
  check(!model.within_limits(invalid), "NaN accepted as within limits");
  bool rejected_nan = false;
  try {
    model.forward(invalid);
  } catch (const std::invalid_argument &) {
    rejected_nan = true;
  }
  check(rejected_nan && model.within_limits(model.lower()) && model.within_limits(model.upper()),
    "nonfinite input and position limits");

  std::mt19937 rng(20261214);
  const auto sample = [&]() {
      return 2. * (static_cast<double>(rng()) / std::mt19937::max()) - 1.;
    };
  const JointVector home = (JointVector() << 0., -.9, 1.7, 0., -.8, 0.).finished();
  unsigned near_success = 0, home_success = 0, kdl_near = 0, kdl_home = 0;
  for (unsigned trial = 0; trial < 48; ++trial) {
    JointVector q = zero;
    JointVector near_seed = zero;
    for (int i = 0; i < 6; ++i) {
      if (trial > 6 || (trial > 0 && static_cast<int>(trial) == i + 1)) {
        q[i] = std::clamp(sample() * 1.8, model.lower()[i] + .2, model.upper()[i] - .2);
      }
      near_seed[i] = q[i] + .12 * sample();
    }
    const auto pose = model.forward(q);
    const auto rotation = pose.linear();
    check((rotation.transpose() * rotation).isIdentity(1e-12) &&
      std::abs(rotation.determinant() - 1.) < 1e-12, "FK rotation group invariants");
    KDL::JntArray kdl_q(6);
    kdl_q.data = q;
    KDL::Frame kdl_pose;
    check(reference.JntToCart(kdl_q, kdl_pose) >= 0, "KDL FK");
    Eigen::Matrix3d kdl_rotation;
    for (int row = 0; row < 3; ++row) {
      for (int col = 0; col < 3; ++col) {
        kdl_rotation(row, col) = kdl_pose.M(row, col);
      }
    }
    const double fk_translation = (pose.translation() -
      Eigen::Vector3d(kdl_pose.p.x(), kdl_pose.p.y(), kdl_pose.p.z())).norm();
    const double fk_rotation = arm_core::rotation_error(rotation, kdl_rotation).norm();
    check(fk_translation < 1e-12 && fk_rotation < 1e-12, "KDL and custom FK disagree");
    arm_core::JointMatrix numeric;
    constexpr double h = 1e-6;
    for (int joint = 0; joint < 6; ++joint) {
      const auto a = model.forward(q + h * JointVector::Unit(joint));
      const auto b = model.forward(q - h * JointVector::Unit(joint));
      numeric.block<3, 1>(0, joint) = (a.translation() - b.translation()) / (2. * h);
      numeric.block<3, 1>(3, joint) = arm_core::rotation_error(a.linear(), b.linear()) / (2. * h);
    }
    const double jacobian_error = (numeric - model.jacobian(q)).cwiseAbs().maxCoeff();
    check(jacobian_error < 3e-9, "Jacobian finite difference");
    const auto dynamics = model.dynamics(q, JointVector::Constant(.3), JointVector::Constant(.5));
    const auto static_dynamics = model.dynamics(q, zero, zero);
    check(dynamics.mass.isApprox(dynamics.mass.transpose(), 1e-12) &&
      dynamics.mass.llt().info() == Eigen::Success, "mass matrix must be symmetric positive definite");
    check(static_dynamics.effort.isApprox(dynamics.gravity, 1e-12), "static effort is gravity");
    for (const bool near : {true, false}) {
      const JointVector seed = near ? near_seed : home;
      const auto start = Clock::now();
      const auto result = model.inverse(pose, seed);
      const double elapsed = std::chrono::duration<double, std::micro>(Clock::now() - start).count();
      KDL::JntArray initial(6), solved(6);
      initial.data = seed;
      const bool reference_success = reference_ik.CartToJnt(initial, kdl_pose, solved) >= 0 &&
        model.within_limits(solved.data);
      if (result) {
        check(model.within_limits(result->position) && result->position_error <= 1e-4 &&
          result->orientation_error <= 2e-4, "IK accepted an out-of-tolerance result");
        ++(near ? near_success : home_success);
      }
      if (reference_success) {
        ++(near ? kdl_near : kdl_home);
      }
      csv << trial << ',' << (near ? "near" : "home") << ',' << fk_translation << ',' <<
        fk_rotation << ',' << jacobian_error << ',' << static_cast<bool>(result) << ',';
      if (result) {
        csv << result->position_error << ',' << result->orientation_error << ',' << result->iterations;
      } else {
        csv << ",,";
      }
      csv << ',' << elapsed << ',' << reference_success << ',' << model.smallest_singular_value(q) <<
        ',' << dynamics.gravity.cwiseAbs().maxCoeff() << ',' << dynamics.effort.cwiseAbs().maxCoeff() <<
        ',' << (dynamics.effort.cwiseAbs().array() / model.effort_limits().array()).maxCoeff() << '\n';
    }
  }
  check(near_success >= 43, "too few near-seed IK successes");
  for (const double x : {1.2, 2., -1.5}) {
    auto unreachable = Eigen::Isometry3d::Identity();
    unreachable.translation().x() = x;
    const auto start = Clock::now();
    const bool result = model.inverse(unreachable, home).has_value();
    check(!result, "accepted unreachable target");
    csv << x << ",unreachable,,,,0,,,," <<
      std::chrono::duration<double, std::micro>(Clock::now() - start).count() << ",,,,,\n";
  }

  // Independent synthetic forbidden region exercised at segment interiors.
  arm_core::Path path{zero, zero, zero, zero, zero};
  path[0][0] = -.8;
  path[1] << -.65, -.4, 0., 0., 0., 0.;
  path[2][1] = -.65;
  path[3] << .5, -.6, 0., 0., 0., 0.;
  path[4][0] = .8;
  const auto valid = [&](const JointVector & q) {
      return model.within_limits(q) && q.head<2>().norm() > .35;
    };
  const auto start = Clock::now();
  const auto optimized = arm_core::refine(path, model.lower(), model.upper(), valid);
  const double elapsed = std::chrono::duration<double, std::micro>(Clock::now() - start).count();
  check(!optimized.empty() && optimized.front() == path.front() && optimized.back() == path.back(),
    "optimizer changed the endpoints");
  check(arm_core::validate_path(optimized, valid, .005), "refined path crosses forbidden set");
  check(!arm_core::validate_path({path.front(), path.back()}, valid), "interior collision missed");
  const auto accel = JointVector::Constant(2.);
  const auto before = arm_core::time_path(path, model.velocity_limits(), accel);
  const auto after = arm_core::time_path(optimized, model.velocity_limits(), accel);
  check(after.curvature_cost < before.curvature_cost, "optimizer did not improve test path curvature");
  check((after.peak_velocity.array() <= model.velocity_limits().array() + 1e-12).all() &&
    (after.peak_acceleration.array() <= accel.array() + 1e-12).all(), "retiming constraint violation");
  std::ofstream opt(std::string(argv[2]) + ".optimization.csv");
  opt << "path,length_rad,duration_s,curvature_rad2,jerk_energy_rad2_s5,peak_rad_s,"
    "peak_rad_s2,wall_us\n";
  for (const auto & entry : {std::pair{"baseline", before}, std::pair{"optimized", after}}) {
    const auto & info = entry.second;
    opt << entry.first << ',' << info.length << ',' << info.time.back() << ',' <<
      info.curvature_cost << ',' << info.jerk_energy << ',' << info.peak_velocity.maxCoeff() << ',' <<
      info.peak_acceleration.maxCoeff() << ',' << (entry.first == std::string("optimized") ?
      elapsed : 0.) << '\n';
  }
  std::ofstream waypoints(std::string(argv[2]) + ".waypoints.csv");
  waypoints << "path,index,time_s,joint_1,joint_2,joint_3,joint_4,joint_5,joint_6\n";
  for (const auto & entry : {std::pair{"baseline", before}, std::pair{"optimized", after}}) {
    for (size_t i = 0; i < entry.second.path.size(); ++i) {
      waypoints << entry.first << ',' << i << ',' << entry.second.time[i];
      for (const double q : entry.second.path[i]) {
        waypoints << ',' << q;
      }
      waypoints << '\n';
    }
  }
  std::cout << "48 configurations: KDL FK and Jacobian checks passed; custom IK near/home "
    << near_success << '/' << home_success << ", KDL LMA near/home " << kdl_near << '/' <<
    kdl_home << ". Unreachable, dynamics and trajectory checks passed.\n";
  return 0;
} catch (const std::exception & error) {
  std::cerr << error.what() << '\n';
  return 1;
}
