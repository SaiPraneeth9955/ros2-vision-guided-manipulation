# Vision-Guided 6-DOF Robotic Manipulation, Dynamics and Trajectory Optimization

A simulated six-axis arm uses an overhead RGB-D camera to locate a cube, plan around workcell obstacles, grasp it with a parallel gripper and verify placement from a fresh image. The project combines C++17 and Eigen manipulator algorithms with Python/OpenCV perception, ROS 2 Jazzy, MoveIt 2, Gazebo Harmonic and ros2_control.

## Pick-and-place demonstration

[Watch the full Gazebo recording (MP4)](results/demo/visual_trial/overhead.mp4) · [Inspect the executed trial](results/demo/visual_trial/summary.json) · [Read the benchmark report](docs/RESULTS.md)

![Recorded Gazebo overhead camera showing the arm grasping, carrying and placing the red cube](results/demo/visual_trial/pick-and-place.gif)

The preview is derived from the recorded Gazebo RGB stream. The cube moves through simulated finger contact and friction. The policy uses camera estimates for control, and the experiment recorder independently uses Gazebo poses to evaluate placement.

| Gazebo Harmonic workcell | RViz2 planning and robot state |
|---|---|
| [![Gazebo screenshot of the six-axis arm carrying the cube](results/demo/gazebo.png)](results/demo/gazebo.png) | [![RViz2 screenshot of the MoveIt planning scene and trajectory](results/demo/rviz.png)](results/demo/rviz.png) |

## Verified results

| Check | Measured outcome |
|---|---|
| Autonomous manipulation | **3/3** successful Gazebo picks, including an obstacle case, and **2/2** expected rejection cases. Settled horizontal placement error ranged from **1.77–8.20 mm**. |
| Planning and tracking | **9/9** successful MoveIt RRTConnect plans in the headless benchmark. Worst arm-stage joint tracking RMSE was **0.54 mrad**. |
| Kinematics and dynamics | FK and the geometric Jacobian checked across **48 configurations**. Custom IK solved **48/48** near-seed and **29/48** fixed-home trials. KDL mass-matrix checks passed at all 48 configurations. |
| Constrained trajectory refinement | On the fixed-knot numerical fixture, path length fell from **2.297 to 1.776 rad** and duration fell from **4.962 to 4.297 s**. Integrated squared jerk increased by about **25%**. |
| RGB-D localization | **390/393** synchronized Gazebo frames detected across three placements. Per-placement median 3D error ranged from **1.64–7.86 mm**. |
| Automated validation | Both packages built with Colcon. Both CTest entries passed, including **11 Python tests**. |

| Live RGB-D detection | Depth visualization |
|---|---|
| [![Red cube detected by the running RGB-D localizer](results/camera_nominal/final_overlay.png)](results/camera_nominal/final_overlay.png) | [![Depth image recorded from the Gazebo camera](results/camera_nominal/final_depth.png)](results/camera_nominal/final_depth.png) |

| Commanded and actual joint positions | Baseline and refined numerical paths |
|---|---|
| [![Six-joint trajectory feedback from the Gazebo arm](results/workcell/nominal/joint_tracking.png)](results/workcell/nominal/joint_tracking.png) | [![Constrained refinement around a synthetic forbidden region](results/numerical/path_refinement.png)](results/numerical/path_refinement.png) |

See the [methodology and raw evidence](docs/RESULTS.md), [engineering audit](docs/AUDIT.md) and [machine-readable results](results/aggregate.json) for units, denominators and retained failed runs.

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

- [C++17 arm core](src/arm_core) implements URDF-based forward kinematics, the spatial Jacobian, damped least-squares inverse kinematics, constrained path refinement and quintic timing. Orocos KDL supplies rigid-body dynamics and independent FK and IK references.
- [Python RGB-D localizer](src/vision_arm/scripts/localize) synchronizes RGB, depth and calibration, estimates the cube center with OpenCV and NumPy, and transforms it into the robot base frame with TF2.
- [C++ task policy](src/vision_arm/src/manipulate.cpp) selects collision-free IK goals, requests MoveIt 2 transit plans, validates and retimes paths, commands ros2_control and checks the final placement with vision. The [workcell package](src/vision_arm) includes the robot model, Gazebo world, controllers and launch files.
- [Engineering notes](docs/ENGINEERING.md) document the math, frame conventions, interfaces, limitations and component ownership.

## Tests and evidence

```bash
VISION_ARM_RECORD_NUMERICAL=1 bash tools/build.sh --core-only
PYTHONPATH="$PWD/src/vision_arm/scripts" python3 -m pytest -q src/vision_arm/test
bash tools/probe_camera.sh results/camera_repeat 0.46 -0.16
bash tools/run.sh python3 tools/run_matrix.py results/workcell_repeat --assert-outcomes
python3 tools/analyze.py results --plots
```

The plot command uses Matplotlib. Repeat trials create new result directories and preserve the original benchmark evidence.

## Limitations

- Numerical IK is seed-dependent. The policy tries multiple seeds, and the benchmark retains the lower fixed-home convergence rate.
- Collision validation samples joint-space segments against a static scene. The model covers the arm and fixtures. The carried cube is outside the collision model.
- The optimization fixture illustrates a length and duration gain alongside higher integrated squared jerk. Dynamics values are estimates from an arm-only model.
- Earlier grasp checks stopped two runs with the cube still held. The current aperture check accounts for lateral shift during transport and still requires camera confirmation after release.
- The staged MoveIt 2.12.4 binary sometimes segfaulted during GUI shutdown after the task returned. The [audit](docs/AUDIT.md) records the observed failure and retests.

## Reviewer documentation

[Engineering notes](docs/ENGINEERING.md) · [Results](docs/RESULTS.md) · [Audit](docs/AUDIT.md) · [Resume evidence](docs/RESUME_EVIDENCE.md) · [Skild AI traceability](docs/TRACEABILITY.md) · [Interview guide](docs/INTERVIEW_GUIDE.md)

## Attribution

The articulated box model, camera workcell, mathematical routines and task code are original to this repository and licensed under [Apache-2.0](LICENSE). Libraries and tools include [Eigen](https://eigen.tuxfamily.org/), [Orocos KDL](https://github.com/orocos/orocos_kinematics_dynamics), [OpenCV](https://opencv.org/), [MoveIt 2](https://moveit.ai/install-moveit2/binary/), [OMPL](https://ompl.kavrakilab.org/), [Gazebo](https://gazebosim.org/docs/harmonic/ros2_integration/) and [gz_ros2_control](https://control.ros.org/jazzy/doc/gz_ros2_control/doc/index.html). Their binary packages retain their upstream licenses.
