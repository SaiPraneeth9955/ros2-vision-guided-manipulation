# Resume evidence

**Vision-Guided 6-DOF Robotic Manipulation, Dynamics and Trajectory Optimization**

Verified stack includes C++17, Python, ROS 2 Jazzy, MoveIt 2, OMPL, Gazebo Harmonic, ros2_control, RViz2, Ubuntu 24.04 WSL2, Eigen, KDL, OpenCV and TF2. The workcell combines a custom six-axis arm, numerical manipulator math, live RGB-D localization and a manipulation policy. [Acceptance audit](AUDIT.md)

## Evidence-backed bullets

- Built a ROS 2 Jazzy and MoveIt 2 manipulation workcell that completed 3/3 Gazebo pick-and-place scenarios, including a post obstacle, with 9/9 RRTConnect plans and at most 0.54 mrad stage tracking RMSE using ros2_control. [Physics and tracking results](RESULTS.md#c-and-f--full-workcell-matrix)
- Implemented Eigen FK, Jacobians, damped IK and constrained trajectory refinement in C++. Validated 48 configurations against KDL and finite differences, solved 48/48 near-seed IK cases, and reduced a collision-constrained benchmark path from 2.297 to 1.776 rad. [Kinematics rows](../results/numerical/benchmark.csv) · [Optimization rows](../results/numerical/benchmark.csv.optimization.csv)
- Built a Python/OpenCV RGB-D localizer on ROS 2 Jazzy and Gazebo Harmonic with timestamped TF2 and depth validation. Detected 390/393 synchronized frames across three placements, with median 3D error of 1.64–7.86 mm by placement. [Camera results](RESULTS.md#e--live-gazebo-rgb-d-localization)

## Contribution and claims

Original work includes the robot geometry, Eigen algorithms, constrained smoothing, retiming, Python perception, task logic, telemetry and tests. Orocos KDL provides rigid-body dynamics; OMPL supplies RRTConnect; Gazebo supplies physics and camera rendering; ros2_control supplies the joint trajectory controllers. Supported ATS terms and claim boundaries are listed in the [traceability matrix](TRACEABILITY.md).

Limit claims to the configured red cube and simulated workcell. The resume should omit measured actuator torque, custom PID, continuous collision guarantees, hard real-time control, learned-policy deployment and physical-hardware operation. IK reached 29/48 from one fixed home seed and the optimization fixture's jerk increased despite lower path length and duration.
