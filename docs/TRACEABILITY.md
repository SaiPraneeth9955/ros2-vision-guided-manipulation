# Skild AI traceability

The original job description was absent from the supplied attachment. This matrix uses the hiring priorities listed in the supplied engineering directive. It can be checked line by line against the original posting when supplied.

| Requirement | Implementation | Verification and limitations |
|---|---|---|
| C++17, Linux, linear algebra | [Eigen-based arm core](../src/arm_core) and [ROS policy](../src/vision_arm/src/manipulate.cpp) | C++ numerical target built with Colcon in Ubuntu 24.04.5. |
| Python and OpenCV | [Geometry](../src/vision_arm/scripts/vision_perception/geometry.py), [ROS node](../src/vision_arm/scripts/localize), [recorder](../src/vision_arm/scripts/record_trial) | Python tests and real RGB-D runs, with source and logs in [results](../results). |
| Forward kinematics and Jacobians | [URDF-based Eigen transform chain](../src/arm_core/src/model.cpp) | 48 FK comparisons to KDL and finite-difference Jacobian checks, retained in [benchmark.csv](../results/numerical/benchmark.csv). |
| Numerical inverse kinematics | [DLS solver](../src/arm_core/src/model.cpp) and [goal selection](../src/vision_arm/src/manipulate.cpp) | Validated offline for near/home seeds and unreachable targets. See the audit for online verification. |
| Robot dynamics | [KDL wrapper](../src/arm_core/src/model.cpp) and [numerical suite](../src/arm_core/test/validation.cpp) | Model effort, gravity and mass matrix verified under arm-only assumptions. |
| ROS 2, Gazebo Harmonic and RGB-D | [World](../src/vision_arm/worlds/workcell.sdf), [bridge](../src/vision_arm/config/bridge.yaml) and [TF launch](../src/vision_arm/launch/workcell.launch.py) | Verified 3D localization at three placements using live ROS messages and evaluation-only pose telemetry. |
| MoveIt 2, collision-aware planning | [SRDF](../src/vision_arm/config/arm.srdf), [OMPL settings](../src/vision_arm/config/moveit.yaml) and [planner client](../src/vision_arm/src/manipulate.cpp) | Nine of nine planning calls succeeded in the benchmark matrix. [Interface probe](../results/visual/interfaces.json) verified table contacts and rejected a colliding pose. |
| Constrained trajectory optimization | [Refinement and timing](../src/arm_core/src/trajectory.cpp) | Numerical validation preserves endpoints, checks interior collisions and shows the geometric cost versus jerk trade-off. |
| Feedback control and timing | [Controller settings](../src/vision_arm/config/controllers.yaml), [action feedback](../src/vision_arm/src/manipulate.cpp) and [recorder](../src/vision_arm/scripts/record_trial) | [Executed tracking](../results/workcell/nominal/tracking.csv) compares reference and simulated position. The control stack uses an existing position-interface joint trajectory controller. |
| Simulation policy and physics | [C++ state machine](../src/vision_arm/src/manipulate.cpp), [trial matrix](../tools/run_matrix.py) | Completed vision-guided contact-based grasping, transport and release in three tested placements, with two expected detection failures. [Trial results](RESULTS.md#c-and-f--full-workcell-matrix) |
| RViz | [Visualization settings](../src/vision_arm/config/workcell.rviz) | Captured MoveIt scene and planned motion in [live RViz](../results/demo/rviz.png). |
| Reproducibility and testing | [Build](../tools/build.sh), [numerical tests](../src/arm_core/test/validation.cpp), [perception tests](../src/vision_arm/test) | Rerun with the documented commands. Retained sources and numerical, camera and available controller telemetry are linked from [results](RESULTS.md). |
