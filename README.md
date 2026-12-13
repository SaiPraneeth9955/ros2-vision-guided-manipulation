# Vision-Guided 6-DOF Robotic Manipulation, Dynamics and Trajectory Optimization

A six-axis arm, parallel gripper and overhead RGB-D camera in a lightweight Gazebo Harmonic workcell. The ROS 2 task uses camera-based object localization, custom C++ inverse kinematics, MoveIt 2 RRTConnect planning, collision-checked trajectory refinement and joint trajectory feedback.

![Gazebo RGB-D camera frame annotated by the running localization node](results/camera_nominal/final_overlay.png)

## Quick start

From PowerShell, open the required distribution with `wsl -d Ubuntu-24.04`. Run the commands below in Ubuntu from the repository root. The checked environment is Ubuntu 24.04.5 LTS, ROS 2 Jazzy, Gazebo Harmonic 8.15.0, Eigen 3.4, Orocos KDL 1.5.1 and OpenCV 4.6.

```bash
sudo apt install ros-jazzy-moveit ros-jazzy-gz-ros2-control \
  ros-jazzy-joint-trajectory-controller ros-jazzy-joint-state-broadcaster
bash tools/build.sh
bash tools/run.sh ros2 launch vision_arm workcell.launch.py auto_start:=true
```

The build and test logs live under `~/.cache/vision-arm` on the Linux filesystem. The project assumes the existing ROS desktop and Gazebo installation, including `ros_gz`, `xacro`, Python OpenCV, NumPy and pytest.

When system installation requires a password, the verified user-local alternative is `python3 tools/validation_prefix.py bash tools/build.sh`. It downloads official debs through APT and extracts them into a Linux home-directory cache without changing system packages.

For RViz, launch with `rviz:=true`. For the Gazebo GUI, use `headless:=false`, which requires WSLg. The server defaults to headless EGL rendering. If the camera never publishes, inspect the simulator's rendering output and check the three camera topics and `/clock`.

You can start or cancel the task from a separate Ubuntu shell in the repository.

```bash
bash tools/run.sh ros2 service call /task/start std_srvs/srv/Trigger '{}'
bash tools/run.sh ros2 service call /task/cancel std_srvs/srv/Trigger '{}'
```

## Architecture

```mermaid
flowchart LR
    SDF[Gazebo workcell] -->|RGB, depth, calibration| B[ros_gz_bridge]
    B --> L[Python localizer]
    TF[Robot state publisher and camera TF] --> L
    L -->|PoseStamped in base_link| P[C++ task policy]
    URDF[URDF and joint limits] --> P
    URDF --> M[MoveIt 2 and OMPL]
    P -->|Custom Eigen IK joint goal| M
    M -->|Geometric path and planning scene| P
    P -->|Validated retimed trajectory| C[ros2_control joint and finger controllers]
    C -->|Joint position commands| SDF
    C -->|Action feedback and joint states| P
    P -->|Status, tracking and trajectories| R[Recorder and RViz]
    SDF -. Evaluation only .-> R
```

- [arm_core](src/arm_core) implements the URDF transform chain, spatial Jacobian, damped IK, constrained refinement and quintic timing. KDL supplies rigid-body dynamics and reference FK and IK solvers.
- [vision_arm](src/vision_arm) contains the robot model, physics scene, ROS configuration, Python RGB-D localizer and C++ task orchestration.
- [Engineering notes](docs/ENGINEERING.md) document the math, frame conventions, interfaces, limitations and component ownership.

## Tests and evidence

```bash
VISION_ARM_RECORD_NUMERICAL=1 bash tools/build.sh --core-only
PYTHONPATH="$PWD/src/vision_arm/scripts" python3 -m pytest -q src/vision_arm/test
bash tools/probe_camera.sh results/camera_repeat 0.46 -0.16
bash tools/run.sh python3 tools/run_matrix.py results/workcell_repeat
python3 tools/analyze.py results --plots
```

[Results and reproducibility](docs/RESULTS.md) link the measured validation and raw data. The workcell completed three Gazebo pick-and-place scenarios and rejected two invalid-input scenarios. The camera probe covers three cube positions. The C++ suite covers 48 configurations, two IK seed regimes, three unreachable targets, KDL dynamics invariants and a constrained path refinement fixture. Open the [execution video](results/demo/visual_trial/overhead.mp4), [Gazebo workcell](results/demo/gazebo.png), [RViz view](results/demo/rviz.png) or [acceptance audit](docs/AUDIT.md).

## Attribution

The articulated box model, camera workcell, mathematical routines and task code are original to this repository and licensed under [Apache-2.0](LICENSE). Libraries and tools include [Eigen](https://eigen.tuxfamily.org/), [Orocos KDL](https://github.com/orocos/orocos_kinematics_dynamics), [OpenCV](https://opencv.org/), [MoveIt 2](https://moveit.ai/install-moveit2/binary/), [OMPL](https://ompl.kavrakilab.org/), [Gazebo](https://gazebosim.org/docs/harmonic/ros2_integration/) and [gz_ros2_control](https://control.ros.org/jazzy/doc/gz_ros2_control/doc/index.html). Their binary packages retain their upstream licenses.
