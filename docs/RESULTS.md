# Results and reproducibility

The local execution platform is Ubuntu 24.04.5 LTS under the explicitly selected Ubuntu-24.04 WSL distribution, ROS 2 Jazzy and Gazebo Harmonic 8.15.0. Numerical metrics and camera processing times use a monotonic wall clock. Camera, joint and controller stamps use simulation time.

MoveIt 2 2.12.4, gz_ros2_control 1.2.20 and JointTrajectoryController 4.43.1 were exercised from a user-local prefix of official Ubuntu and Jazzy packages. The full Colcon build and both CTest entries passed. The Python entry ran 11 tests. The five-scenario physics matrix exited with all assertions satisfied.

## A and B · Kinematics

The C++ validation uses 48 deterministic configurations including the zero pose, individual joint movements and varied joint-space samples. KDL FK agrees to the stored precision in position and within 2.78 × 10⁻¹⁷ rad in orientation. The maximum absolute Jacobian difference was 1.96 × 10⁻¹⁰ against central differences. Individual translational Jacobian terms use m/rad and angular terms use rad/rad.

| IK cases | Custom solved | KDL LMA solved in bounds | Custom max position and orientation error on solved cases |
|---|---:|---:|---|
| Near original pose | 48/48 | 48/48 | 0.100 mm and 0.183 mrad |
| Fixed home seed | 29/48 | 46/48 | 0.100 mm and 0.188 mrad |
| Beyond reach | 0/3 | — | — |

Both solvers target the same KDL FK poses and start from the same respective seeds. KDL uses its solver return code plus the URDF bound test. The custom solver uses independently checked 0.1 mm and 0.2 mrad tolerances and includes joint projection inside the iteration. Timing in each raw row includes the entire custom solve, including failed attempts. [Raw FK, Jacobian, IK and dynamics CSV](../results/numerical/benchmark.csv)

Custom IK median and P95 wall time were 17.95 and 73.37 µs for near seeds, and 93.24 and 170.84 µs for the fixed home seed.

## Dynamics

All 48 KDL mass matrices passed symmetry and positive-definiteness checks. Static torque matched KDL gravity torque. Across those poses the maximum per-case gravity peak was 12.78 N·m. At the synthetic 0.3 rad/s and 0.5 rad/s² input the maximum modeled effort was 12.34 N·m, with a maximum effort-to-limit ratio of 13.71%. These calculations exclude fingers and the cube and use no measured motor torque.

## D · Constrained refinement fixture

The synthetic two-joint forbidden disk isolates the optimizer and checks both interior collisions and endpoint preservation. The baseline and refined path use the same knot count and analytic per-segment velocity and acceleration limits.

| Metric | Baseline | Refined |
|---|---:|---:|
| Joint path length (rad) | 2.29693 | 1.77590 |
| Analytic trajectory duration (s) | 4.96186 | 4.29702 |
| Squared second differences (rad²) | 0.72750 | 0.09975 |
| Integrated squared jerk (rad²/s⁵) | 318.813 | 397.177 |
| Peak joint velocity (rad/s) | 0.88972 | 0.72028 |
| Peak joint acceleration (rad/s²) | 2.00000 | 2.00000 |

Both paths passed sampled feasibility. Refinement lowered geometric length and curvature and increased integrated squared jerk by about 25%. [Raw optimization CSV](../results/numerical/benchmark.csv.optimization.csv) · [Planner waypoints](../results/numerical/benchmark.csv.waypoints.csv)

![Numerical trajectory refinement around the synthetic forbidden zone](../results/numerical/path_refinement.png)

## E · Live Gazebo RGB-D localization

Each camera-only trial rendered the live cube and subscribed to synchronized RGB, depth and CameraInfo. Ground-truth cube centers came from Gazebo's evaluation-only pose stream after the cube settled. Detection counts have synchronized callback count as the denominator.

| Cube center (m) | Detections | Median / P95 position error (mm) | Median / P95 processing (ms) |
|---|---:|---:|---:|
| (0.46, −0.16, 0.295) | 128/129 | 5.15 / 5.15 | 1.55 / 1.84 |
| (0.40, −0.235, 0.295) | 129/130 | 7.86 / 7.86 | 1.58 / 2.01 |
| (0.56, 0.14, 0.295) | 133/134 | 1.64 / 1.64 | 1.87 / 2.47 |

All streams were 320 × 240 with rgb8, 32FC1 depth, a common optical frame and fx = fy = 260.967 px. Each trial included one startup frame without coherent red depth. The offset and far probes overlapped on the same laptop, so timing is descriptive of those runs. Python tests also exercise zero, negative, infinite, NaN and out-of-range depth. [Nominal frames](../results/camera_nominal/perception.jsonl) · [Offset frames](../results/camera_offset/perception.jsonl) · [Far frames](../results/camera_far/perception.jsonl) · [Nominal depth view](../results/camera_nominal/final_depth.png)

## C and F · Full workcell matrix

The matrix launched a fresh Gazebo process and ROS domain for each scenario. The three eligible picks all completed. Each success moved the cube over the table, released it onto the placement target, returned the arm home and received a new confirming camera observation. The recorder independently verified the settled cube positions through the Gazebo pose stream.

| Scenario | Task result | Task wall time (s) | Final horizontal placement error from Gazebo (mm) |
|---|---|---:|---:|
| [Nominal](../results/workcell/nominal/summary.json) | Succeeded | 24.71 | 1.77 |
| [Offset](../results/workcell/offset/summary.json) | Succeeded | 24.18 | 8.20 |
| [Post obstacle](../results/workcell/obstacle/summary.json) | Succeeded | 23.91 | 5.74 |
| [Outside pick region](../results/workcell/out_of_region/summary.json) | Rejected at detection | — | — |
| [Missing perception](../results/workcell/missing_perception/summary.json) | Timed out at detection | — | — |

The nine RRTConnect transit requests succeeded. Wall planning latency ranged from 15.00 to 22.59 ms, with a median of 19.16 ms. The three approaches, three carries and three returns used a validated MoveIt scene; the other execution stages used collision-checked vertical IK. A separate live interface check confirmed that MoveIt accepted the home state, identified table contacts for a deliberately intersecting pose, and that the arm action server rejected an unknown joint. [Live interface check](../results/visual/interfaces.json)

The median joint state interval was 0.010 simulation seconds. Worst stage tracking RMSE across the 21 completed arm motions was 0.538 mrad. The maximum reconstructed Cartesian endpoint error from final joint feedback was 0.834 µm after settling. Both metrics reflect a position-interface simulation. They do not measure physical robot accuracy. [Nominal tracking plot](../results/workcell/nominal/joint_tracking.png) · [Raw tracking feedback](../results/workcell/nominal/tracking.csv)

Every stage's baseline and candidate use the same timing method and velocity/acceleration limits. Transit shortcutting changes the number of zero-velocity knots, so duration and discrete curvature there depend on path sampling. Use the fixed-knot synthetic comparison for an isolated assessment of refinement. The callback counts and all stage-specific limits, timing and tracking summaries can be regenerated from the CSV and JSONL files. [Machine-readable aggregate](../results/aggregate.json)

```bash
bash tools/run.sh python3 tools/run_matrix.py results/workcell_repeat --assert-outcomes
python3 tools/analyze.py results --plots --output results/aggregate.json
bash tools/run_visual.sh results/visual_repeat
```

The [overhead video](../results/demo/visual_trial/overhead.mp4), the [Gazebo grasp screenshot](../results/demo/gazebo.png), the [RViz plan](../results/demo/rviz.png), and the [before](../results/workcell/nominal/initial_overlay.png) and [after](../results/workcell/nominal/final_overlay.png) camera frames show the executed system. See the [acceptance audit](AUDIT.md) for preserved failures.
