#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <future>
#include <map>
#include <mutex>
#include <optional>
#include <sstream>
#include <stdexcept>
#include <thread>

#include <control_msgs/action/follow_joint_trajectory.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <moveit/move_group_interface/move_group_interface.hpp>
#include <moveit/planning_scene/planning_scene.hpp>
#include <moveit/planning_scene_interface/planning_scene_interface.hpp>
#include <moveit/robot_state/conversions.hpp>
#include <moveit_msgs/msg/display_trajectory.hpp>
#include <moveit_msgs/srv/get_planning_scene.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_action/rclcpp_action.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <shape_msgs/msg/solid_primitive.hpp>
#include <std_msgs/msg/string.hpp>
#include <std_srvs/srv/trigger.hpp>

#include "arm_core/model.hpp"
#include "arm_core/trajectory.hpp"

namespace
{
using namespace std::chrono_literals;
using arm_core::JointVector;
using arm_core::Path;
using Clock = std::chrono::steady_clock;
using Follow = control_msgs::action::FollowJointTrajectory;
using Snapshot = moveit_msgs::srv::GetPlanningScene;
using Trigger = std_srvs::srv::Trigger;
using Pose = geometry_msgs::msg::PoseStamped;
using JointState = sensor_msgs::msg::JointState;
constexpr double pi = 3.14159265358979323846;

double elapsed_ms(Clock::time_point start)
{
  return std::chrono::duration<double, std::milli>(Clock::now() - start).count();
}

struct Spin
{
  explicit Spin(const rclcpp::Node::SharedPtr & node)
  {
    executor.add_node(node);
    worker = std::thread([this]() {executor.spin();});
  }

  ~Spin()
  {
    executor.cancel();
    worker.join();
  }
  rclcpp::executors::SingleThreadedExecutor executor;
  std::thread worker;
};

moveit_msgs::msg::CollisionObject box(const std::string & id, const Eigen::Vector3d & size,
  const Eigen::Vector3d & center)
{
  moveit_msgs::msg::CollisionObject object;
  object.id = id;
  object.header.frame_id = "base_link";
  object.pose.orientation.w = 1.;
  shape_msgs::msg::SolidPrimitive primitive;
  primitive.type = shape_msgs::msg::SolidPrimitive::BOX;
  primitive.dimensions = {size.x(), size.y(), size.z()};
  geometry_msgs::msg::Pose pose;
  pose.position.x = center.x();
  pose.position.y = center.y();
  pose.position.z = center.z();
  pose.orientation.w = 1.;
  object.primitives.push_back(primitive);
  object.primitive_poses.push_back(pose);
  object.operation = moveit_msgs::msg::CollisionObject::ADD;
  return object;
}

class Policy
{
public:
  explicit Policy(rclcpp::Node::SharedPtr node)
  : node_(std::move(node)), model_(node_->get_parameter("robot_description").as_string())
  {
    status_ = node_->create_publisher<std_msgs::msg::String>(
      "/task/status", rclcpp::QoS(1).transient_local());
    metrics_ = node_->create_publisher<std_msgs::msg::String>("/task/metrics", 100);
    feedback_ = node_->create_publisher<std_msgs::msg::String>("/task/tracking", 100);
    display_ = node_->create_publisher<moveit_msgs::msg::DisplayTrajectory>(
      "/display_planned_path", rclcpp::QoS(1).transient_local());
    pose_sub_ = node_->create_subscription<Pose>("/object_pose", 10,
      [this](Pose::SharedPtr pose) {
        const std::lock_guard<std::mutex> lock(data_mutex_);
        detection_ = std::move(pose);
      });
    joint_sub_ = node_->create_subscription<JointState>("/joint_states", rclcpp::SensorDataQoS(),
      [this](JointState::SharedPtr state) {
        const std::lock_guard<std::mutex> lock(data_mutex_);
        joints_ = std::move(state);
      });
    start_ = node_->create_service<Trigger>("/task/start",
      [this](Trigger::Request::SharedPtr, Trigger::Response::SharedPtr response) {
        bool idle = false;
        response->success = busy_.compare_exchange_strong(idle, true);
        response->message = response->success ? "Task accepted" : "Task already active";
        if (response->success) {
          requested_ = true;
        }
      });
    cancel_ = node_->create_service<Trigger>("/task/cancel",
      [this](Trigger::Request::SharedPtr, Trigger::Response::SharedPtr response) {
        response->success = busy_.load();
        response->message = response->success ? "Cancellation requested" : "Task idle";
        cancelled_ = response->success;
      });
    arm_ = rclcpp_action::create_client<Follow>(node_, "/arm_controller/follow_joint_trajectory");
    fingers_ = rclcpp_action::create_client<Follow>(node_, "/finger_controller/follow_joint_trajectory");
    scene_client_ = node_->create_client<Snapshot>("/get_planning_scene");
    set_status("idle");
  }

  void run(bool automatic, bool obstacle)
  {
    if (automatic) {
      busy_ = true;
      requested_ = true;
    }
    while (rclcpp::ok()) {
      if (!requested_.exchange(false)) {
        std::this_thread::sleep_for(40ms);
        continue;
      }
      set_status("running");
      stage_ = "initialize";
      const auto start = Clock::now();
      try {
        check_cancelled();
        if (!move_group_) {
          move_group_ = std::make_unique<moveit::planning_interface::MoveGroupInterface>(
            node_, "arm", nullptr, rclcpp::Duration::from_seconds(18.));
        }
        move_group_->setPlannerId("RRTConnect");
        move_group_->setPlanningTime(3.);
        move_group_->setNumPlanningAttempts(1);
        if (!arm_->wait_for_action_server(20s) || !fingers_->wait_for_action_server(10s) ||
          !scene_client_->wait_for_service(5s))
        {
          throw std::runtime_error("Controller or planning scene unavailable");
        }
        moveit::planning_interface::PlanningSceneInterface world("", false);
        std::vector<moveit_msgs::msg::CollisionObject> fixtures{
          box("table", {.56, .78, .27}, {.46, 0., .135})};
        if (obstacle) {
          fixtures.push_back(box("obstacle", {.07, .09, .14}, {.43, .025, .34}));
        }
        if (!world.applyCollisionObjects(fixtures)) {
          throw std::runtime_error("Unable to apply workcell collision objects");
        }
        pick_and_place();
        metric("task,success," + std::to_string(elapsed_ms(start)));
        set_status("succeeded");
      } catch (const std::exception & error) {
        metric("task,failure," + std::to_string(elapsed_ms(start)));
        set_status(std::string("failed: ") + stage_ + ": " + error.what());
      }
      cancelled_ = false;
      busy_ = false;
    }
  }

private:
  void set_status(const std::string & state)
  {
    std_msgs::msg::String message;
    message.data = state;
    status_->publish(message);
    RCLCPP_INFO(node_->get_logger(), "%s", state.c_str());
  }

  void metric(const std::string & record)
  {
    std_msgs::msg::String message;
    message.data = record;
    metrics_->publish(message);
    RCLCPP_INFO(node_->get_logger(), "%s", record.c_str());
  }

  void stage(const std::string & value)
  {
    stage_ = value;
    check_cancelled();
    set_status(value);
  }

  void check_cancelled() const
  {
    if (cancelled_ || !rclcpp::ok()) {
      throw std::runtime_error("Cancelled");
    }
  }

  Eigen::Vector3d object_pose(const rclcpp::Time & since, std::chrono::seconds timeout)
  {
    const auto deadline = Clock::now() + timeout;
    while (Clock::now() < deadline) {
      check_cancelled();
      {
        const std::lock_guard<std::mutex> lock(data_mutex_);
        if (detection_ && detection_->header.frame_id == "base_link") {
          const rclcpp::Time stamp(detection_->header.stamp, since.get_clock_type());
          const double age = (node_->now() - stamp).seconds();
          const auto & p = detection_->pose.position;
          const Eigen::Vector3d xyz(p.x, p.y, p.z);
          if (stamp > since && age >= -0.07 && age <= 0.45 && xyz.allFinite()) {
            return xyz;
          }
        }
      }
      std::this_thread::sleep_for(25ms);
    }
    throw std::runtime_error("Timed out waiting for a fresh camera detection");
  }

  std::vector<double> positions(const std::vector<std::string> & names) const
  {
    const std::lock_guard<std::mutex> lock(data_mutex_);
    if (!joints_ || joints_->name.size() != joints_->position.size()) {
      throw std::runtime_error("Missing or malformed joint feedback");
    }
    const double age = (node_->now() - rclcpp::Time(
        joints_->header.stamp, node_->get_clock()->get_clock_type())).seconds();
    if (age < -0.08 || age > 0.4) {
      throw std::runtime_error("Stale joint feedback");
    }
    std::vector<double> values;
    for (const auto & name : names) {
      const auto index = std::find(joints_->name.begin(), joints_->name.end(), name);
      if (index == joints_->name.end()) {
        throw std::runtime_error("Missing joint " + name);
      }
      const double position = joints_->position[index - joints_->name.begin()];
      if (!std::isfinite(position)) {
        throw std::runtime_error("Nonfinite joint " + name);
      }
      values.push_back(position);
    }
    return values;
  }

  std::vector<std::string> arm_names() const
  {
    return {model_.names().begin(), model_.names().end()};
  }

  JointVector arm_position() const
  {
    const auto values = positions(arm_names());
    const JointVector q = Eigen::Map<const JointVector>(values.data());
    if (!model_.within_limits(q)) {
      throw std::runtime_error("Joint feedback outside the arm position limits");
    }
    return q;
  }

  planning_scene::PlanningScenePtr snapshot()
  {
    auto request = std::make_shared<Snapshot::Request>();
    request->components.components = 1023;
    auto response = scene_client_->async_send_request(request);
    if (response.wait_for(3s) != std::future_status::ready) {
      scene_client_->remove_pending_request(response);
      throw std::runtime_error("Planning scene snapshot timed out");
    }
    auto scene = std::make_shared<planning_scene::PlanningScene>(move_group_->getRobotModel());
    if (!scene->setPlanningSceneMsg(response.get()->scene)) {
      throw std::runtime_error("Invalid planning scene snapshot");
    }
    return scene;
  }

  JointVector solve(const Eigen::Isometry3d & target, const JointVector & near,
    const arm_core::StateCheck & valid)
  {
    const auto start = Clock::now();
    const JointVector bent = (JointVector() << 0., -.65, 1.25, 0., 1.0, 0.).finished();
    JointVector opposite = -bent;
    opposite[4] = 2.0;
    for (const auto & seed : {near, bent, opposite}) {
      const auto solution = model_.inverse(target, seed);
      if (solution && valid(solution->position)) {
        std::ostringstream row;
        row << "ik," << stage_ << ',' << elapsed_ms(start) << ',' << solution->iterations << ',' <<
          solution->position_error << ',' << solution->orientation_error;
        metric(row.str());
        return solution->position;
      }
    }
    metric("ik_failure," + stage_ + "," + std::to_string(elapsed_ms(start)));
    throw std::runtime_error("Custom IK found no collision-free configuration");
  }

  static Eigen::Isometry3d downward(const Eigen::Vector3d & point)
  {
    auto pose = Eigen::Isometry3d::Identity();
    pose.linear() = Eigen::AngleAxisd(pi / 2, Eigen::Vector3d::UnitY()).toRotationMatrix();
    pose.translation() = point;
    return pose;
  }

  arm_core::StateCheck checker(const planning_scene::PlanningScenePtr & scene)
  {
    return [this, scene, state = scene->getCurrentState()](const JointVector & q) mutable {
        if (!model_.within_limits(q)) {
          return false;
        }
        for (size_t i = 0; i < model_.names().size(); ++i) {
          state.setVariablePosition(model_.names()[i], q[i]);
        }
        state.update();
        return !scene->isStateColliding(state);
      };
  }

  void move(const Eigen::Vector3d & target, bool linear,
    const std::optional<JointVector> & fixed_goal = std::nullopt)
  {
    const auto initial = arm_position();
    const auto scene = snapshot();
    auto valid = checker(scene);
    Path baseline{initial};
    if (linear) {
      const auto current = model_.forward(initial);
      const auto samples = std::max(1, static_cast<int>(
          std::ceil((current.translation() - target).norm() / .032)));
      for (int i = 1; i <= samples; ++i) {
        const double fraction = static_cast<double>(i) / samples;
        const Eigen::Vector3d position = current.translation() +
          fraction * (target - current.translation());
        baseline.push_back(solve(downward(position), baseline.back(), valid));
      }
    } else {
      const JointVector goal = fixed_goal ? *fixed_goal : solve(downward(target), initial, valid);
      if (!valid(goal)) {
        throw std::runtime_error("Goal configuration is in collision or outside bounds");
      }
      move_group_->setStartStateToCurrentState();
      std::map<std::string, double> joint_target;
      for (size_t i = 0; i < model_.names().size(); ++i) {
        joint_target.emplace(model_.names()[i], goal[i]);
      }
      if (!move_group_->setJointValueTarget(joint_target)) {
        throw std::runtime_error("MoveIt rejected the joint target");
      }
      moveit::planning_interface::MoveGroupInterface::Plan result;
      const auto start = Clock::now();
      const auto planned = move_group_->plan(result);
      metric("planning," + stage_ + "," + std::to_string(elapsed_ms(start)) + "," +
        std::to_string(planned.val));
      if (planned != moveit::core::MoveItErrorCode::SUCCESS) {
        throw std::runtime_error("MoveIt RRTConnect could not plan");
      }
      const auto & jt = result.trajectory.joint_trajectory;
      std::vector<size_t> ordering;
      for (const auto & joint : model_.names()) {
        const auto entry = std::find(jt.joint_names.begin(), jt.joint_names.end(), joint);
        if (entry == jt.joint_names.end()) {
          throw std::runtime_error("MoveIt path omitted " + joint);
        }
        ordering.push_back(entry - jt.joint_names.begin());
      }
      for (const auto & point : jt.points) {
        JointVector q;
        for (size_t i = 0; i < ordering.size(); ++i) {
          q[i] = point.positions.at(ordering[i]);
        }
        if ((baseline.back() - q).norm() > 1e-5) {
          baseline.push_back(q);
        }
      }
    }

    constexpr double collision_resolution = .0125;
    auto validation = checker(snapshot());
    if (!arm_core::validate_path(baseline, validation, collision_resolution)) {
      throw std::runtime_error("Baseline failed independent collision checking");
    }
    if (baseline.size() == 1) {
      return;
    }
    const auto optimize_start = Clock::now();
    Path optimized = baseline;
    if (!linear) {
      Path simplified{baseline.front()};
      for (size_t first = 0; first + 1 < baseline.size();) {
        size_t last = baseline.size() - 1;
        while (last > first + 1 &&
          !arm_core::validate_path({baseline[first], baseline[last]}, validation, collision_resolution))
        {
          --last;
        }
        simplified.push_back(baseline[last]);
        first = last;
      }
      optimized = arm_core::refine(simplified, model_.lower(), model_.upper(),
        validation, 12, collision_resolution);
    }
    bool fallback = optimized.empty() ||
      !arm_core::validate_path(optimized, validation, collision_resolution * .5);
    if (fallback) {
      if (!arm_core::validate_path(baseline, validation, collision_resolution * .5)) {
        throw std::runtime_error("Baseline and optimized path failed final collision checking");
      }
      optimized = baseline;
    }
    const bool carrying = stage_ == "lift" || stage_ == "carry" || stage_ == "lower";
    const JointVector velocity = model_.velocity_limits() * (carrying ? .38 : .60);
    const JointVector acceleration = JointVector::Constant(carrying ? .75 : 1.6);
    const auto trajectory = arm_core::time_path(optimized, velocity, acceleration);
    const auto original = arm_core::time_path(baseline, velocity, acceleration);
    std::ostringstream row;
    row << "trajectory," << stage_ << ',' << elapsed_ms(optimize_start);
    for (const auto * path : {&original, &trajectory}) {
      row << ',' << path->path.size() << ',' << path->length << ',' << path->time.back() <<
        ',' << path->curvature_cost << ',' << path->jerk_energy << ',' <<
        path->peak_velocity.maxCoeff() << ',' << path->peak_acceleration.maxCoeff();
    }
    row << ',' << fallback;
    metric(row.str());
    follow_arm(trajectory, scene->getCurrentState());
  }

  void follow_arm(const arm_core::Trajectory & timed, const moveit::core::RobotState & start_state)
  {
    trajectory_msgs::msg::JointTrajectory command;
    command.joint_names = arm_names();
    for (size_t i = 0; i < timed.path.size(); ++i) {
      const auto & q = timed.path[i];
      trajectory_msgs::msg::JointTrajectoryPoint point;
      point.positions.assign(q.data(), q.data() + 6);
      point.velocities.assign(6, 0.);
      point.accelerations.assign(6, 0.);
      point.time_from_start = rclcpp::Duration::from_seconds(timed.time[i]);
      command.points.push_back(point);
    }
    moveit_msgs::msg::DisplayTrajectory display;
    display.model_id = "vision_arm";
    moveit::core::robotStateToRobotStateMsg(start_state, display.trajectory_start);
    moveit_msgs::msg::RobotTrajectory geometry;
    geometry.joint_trajectory = command;
    display.trajectory.push_back(std::move(geometry));
    display_->publish(display);

    struct Tracking
    {
      std::mutex mutex;
      double sum = 0.;
      size_t count = 0;
    };
    const auto tracking = std::make_shared<Tracking>();
    const auto name = stage_;
    rclcpp_action::Client<Follow>::SendGoalOptions options;
    options.feedback_callback = [tracking, name, publish = feedback_](
      auto, const Follow::Feedback::ConstSharedPtr feedback) {
        if (feedback->error.positions.size() != 6 || feedback->actual.positions.size() != 6 ||
          feedback->desired.positions.size() != 6)
        {
          return;
        }
        std::ostringstream row;
        row << name << ',' << rclcpp::Time(feedback->header.stamp).seconds();
        const std::lock_guard<std::mutex> lock(tracking->mutex);
        for (size_t i = 0; i < 6; ++i) {
          const double error = feedback->error.positions[i];
          tracking->sum += error * error;
          ++tracking->count;
          row << ',' << feedback->desired.positions[i] << ',' << feedback->actual.positions[i];
        }
        std_msgs::msg::String message;
        message.data = row.str();
        publish->publish(message);
      };
    const auto start = Clock::now();
    send(arm_, command, timed.time.back(), options);
    const auto actual = arm_position();
    const auto error = actual - timed.path.back();
    const double tcp_error = (model_.forward(actual).translation() -
      model_.forward(timed.path.back()).translation()).norm();
    const std::lock_guard<std::mutex> lock(tracking->mutex);
    std::ostringstream row;
    row << "tracking," << name << ',' << elapsed_ms(start) << ',' << tracking->count / 6 << ',';
    if (tracking->count) {
      row << std::sqrt(tracking->sum / tracking->count);
    }
    row << ',' << error.cwiseAbs().maxCoeff() << ',' << tcp_error;
    metric(row.str());
  }

  void send(const rclcpp_action::Client<Follow>::SharedPtr & client,
    const trajectory_msgs::msg::JointTrajectory & trajectory, double duration,
    const rclcpp_action::Client<Follow>::SendGoalOptions & options = {})
  {
    check_cancelled();
    Follow::Goal goal;
    goal.trajectory = trajectory;
    auto accepted = client->async_send_goal(goal, options);
    if (accepted.wait_for(4s) != std::future_status::ready) {
      client->async_cancel_all_goals();
      throw std::runtime_error("Controller did not acknowledge the trajectory");
    }
    const auto handle = accepted.get();
    if (!handle) {
      throw std::runtime_error("Controller rejected the trajectory");
    }
    auto done = client->async_get_result(handle);
    const auto end = Clock::now() + std::chrono::duration<double>(duration * 3. + 6.);
    while (done.wait_for(50ms) != std::future_status::ready) {
      if (cancelled_ || !rclcpp::ok() || Clock::now() > end) {
        client->async_cancel_goal(handle).wait_for(2s);
        throw std::runtime_error(cancelled_ ? "Cancelled" : "Execution timed out");
      }
    }
    const auto result = done.get();
    if (result.code != rclcpp_action::ResultCode::SUCCEEDED ||
      !result.result || result.result->error_code != Follow::Result::SUCCESSFUL)
    {
      throw std::runtime_error(result.result ? result.result->error_string : "Execution interrupted");
    }
  }

  std::vector<std::string> finger_names_{"left_finger_joint", "right_finger_joint"};

  void grip(double gap_half)
  {
    trajectory_msgs::msg::JointTrajectory command;
    command.joint_names = finger_names_;
    trajectory_msgs::msg::JointTrajectoryPoint opening;
    opening.positions = positions(finger_names_);
    opening.velocities = {0., 0.};
    auto goal = opening;
    goal.positions = {gap_half, gap_half};
    goal.time_from_start = rclcpp::Duration::from_seconds(.85);
    command.points = {opening, goal};
    send(fingers_, command, .85);
  }

  void ensure_contact(bool centered = false)
  {
    const auto finger = positions(finger_names_);
    metric("grasp_aperture," + stage_ + "," + std::to_string(finger[0]) + "," +
      std::to_string(finger[1]));
    // The sum estimates object width even when the contact shifts laterally.
    // Require bilateral travel at acquisition, then permit a shifted cube during transport.
    const double aperture = finger[0] + finger[1];
    const double min_travel = *std::min_element(finger.begin(), finger.end());
    const double max_travel = *std::max_element(finger.begin(), finger.end());
    if (aperture < .017 || aperture > .034 ||
      min_travel < -.001 || max_travel > .026 ||
      (centered && (min_travel < .001 || max_travel > .0235)))
    {
      throw std::runtime_error("Finger aperture is inconsistent with retaining the cube");
    }
  }

  void pick_and_place()
  {
    const Eigen::Vector3d place(.47, .22, .296);
    const JointVector home = (JointVector() << 0., -.9, 1.7, 0., -.8, 0.).finished();
    stage("detect");
    const auto pick = object_pose(node_->now(), 12s);
    if (pick.x() < .275 || pick.x() > .60 || std::abs(pick.y()) > .31 ||
      std::abs(pick.z() - .295) > .022 || (pick - place).head<2>().norm() < .085)
    {
      throw std::runtime_error("Perceived cube is outside the configured pick region");
    }
    metric("pick_xyz," + std::to_string(pick.x()) + "," + std::to_string(pick.y()) + "," +
      std::to_string(pick.z()));
    const Eigen::Vector3d lift(0., 0., .155);
    stage("open");
    grip(.024);
    stage("approach");
    move(pick + lift, false);
    stage("descend");
    move(pick, true);
    stage("grasp");
    grip(0.);
    ensure_contact(true);
    stage("lift");
    move(pick + lift, true);
    ensure_contact();
    stage("carry");
    move(place + lift, false);
    ensure_contact();
    stage("lower");
    move(place, true);
    stage("release");
    grip(.024);
    stage("retreat");
    move(place + lift, true);
    stage("home");
    move(Eigen::Vector3d::Zero(), false, home);
    stage("verify");
    const auto actual = object_pose(node_->now(), 8s);
    const auto error = actual - place;
    metric("placement," + std::to_string(error.head<2>().norm()) + "," + std::to_string(error.z()));
    if (error.head<2>().norm() > .045 || std::abs(error.z()) > .026) {
      throw std::runtime_error("Camera did not confirm the placement");
    }
  }

  rclcpp::Node::SharedPtr node_;
  arm_core::Model model_;
  mutable std::mutex data_mutex_;
  Pose::SharedPtr detection_;
  JointState::SharedPtr joints_;
  std::unique_ptr<moveit::planning_interface::MoveGroupInterface> move_group_;
  rclcpp_action::Client<Follow>::SharedPtr arm_, fingers_;
  rclcpp::Client<Snapshot>::SharedPtr scene_client_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr status_, metrics_, feedback_;
  rclcpp::Publisher<moveit_msgs::msg::DisplayTrajectory>::SharedPtr display_;
  rclcpp::Subscription<Pose>::SharedPtr pose_sub_;
  rclcpp::Subscription<JointState>::SharedPtr joint_sub_;
  rclcpp::Service<Trigger>::SharedPtr start_, cancel_;
  std::atomic<bool> requested_{false}, busy_{false}, cancelled_{false};
  std::string stage_ = "initialize";
};
}  // namespace

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  const auto node = std::make_shared<rclcpp::Node>("manipulate",
      rclcpp::NodeOptions().automatically_declare_parameters_from_overrides(true));
  try {
    const auto automatic = node->get_parameter_or("auto_start", false);
    const auto obstacle = node->get_parameter_or("obstacle", false);
    Policy policy(node);
    Spin spin(node);
    policy.run(automatic, obstacle);
  } catch (const std::exception & error) {
    RCLCPP_FATAL(node->get_logger(), "%s", error.what());
    rclcpp::shutdown();
    return 1;
  }
  rclcpp::shutdown();
  return 0;
}
