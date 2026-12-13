# Engineering acceptance audit

This audit checks executed evidence against the portfolio directive and traces feature claims to source and recorded outcomes.

| Acceptance item | Evidence | Audit status |
|---|---|---|
| Ubuntu 24.04 Jazzy Colcon build | `bash tools/build.sh` with the official Jazzy packages staged in a user-local prefix | Both packages built |
| C++ and Python automation | Colcon CTest suite and pytest tests | Both CTest entries passed, including 11 Python tests |
| Model and custom FK/Jacobian | KDL comparison, zero and individual-joint fixtures, central differences, singularity and invalid-input checks | Passed numerically at 48 configurations |
| Numerical IK | Same targets and seeds exercised by custom DLS and KDL LMA, plus three unreachable targets. Stage metrics log custom IK results before planning or vertical execution. | Numerically and operationally verified. 19 fixed-seed offline failures preserved |
| Dynamics | KDL link mass/inertia, gravity, Coriolis and mass matrix checks | Verified calculations for the arm-only model |
| Constrained refinement | Fixed endpoints and synthetic interior collision revalidation, analytic peak velocity/acceleration | Passed numerical test. Jerk increased in the retained comparison |
| Live camera and TF2 | Three Gazebo/ROS RGB-D probe trials compared with physics pose telemetry | Passed in Gazebo, 390/393 frames detected |
| Gazebo robot and ros2_control | Integration launch logs | Robot spawned and three controllers activated |
| MoveIt, tracking, manipulation and RViz | [Five-case assertion matrix](../results/workcell_final), [live interface probe](../results/demo/interfaces.json) and [RViz capture](../results/demo/rviz.png) | Verified full Gazebo pick-and-place, controller tracking, collision rejection and visualization |
| Genuine visual evidence | RGB, annotated RGB and depth PNGs from Gazebo streams, plus numerical trajectory plot | Available in [results](../results) |
| Hiring claims | [Traceability](TRACEABILITY.md) and [resume evidence](RESUME_EVIDENCE.md) | Original posting absent, directive priorities mapped |

## Full workcell outcomes

The first integration attempt loaded the Gazebo robot, camera and controllers. The temporary package prefix omitted the Ubuntu multiarch directory from its dynamic library search. As a result MoveIt could not load OMPL and RViz could not load the MoveIt display plugin. The prefix setup now includes the staged ROS multiarch directory. The failed trial is retained under [workcell_debug](../results/workcell_debug).

The [next trial](../results/workcell_nominal/nominal/summary.json) reached the target with the cube still between the fingers at transport height, but one finger exceeded the initial centered-grasp threshold. The policy now uses slower carrying trajectories and checks total aperture plus individual travel bounds. All three positive scenarios passed with the updated policy. Missing and out-of-region detections both stopped before manipulation. The corrected fault path and headless outcomes are retained under [workcell](../results/workcell).

The full [repeat matrix](../results/workcell_final) required independent Gazebo confirmation of cube transfer on success and a stationary cube with no arm trajectory feedback on rejection. The [successful visual trial](../results/visual/visual_trial/summary.json) and [live interface probe](../results/visual/interfaces.json) verified visualization, collision rejection and malformed command rejection.

Another [visual run](../results/visual_final/visual_trial/summary.json) exposed a second false rejection. One finger reached near zero travel while the opposite finger remained displaced, with the cube still held at the correct transport point. The current guard requires bilateral travel only at acquisition and checks total aperture and travel bounds in flight. Final camera and independent physics placement checks still apply.

The [latest GUI run](../results/demo/visual_trial/summary.json) completed transport, release, return and vision verification with the revised guard. The [overhead video](../results/demo/visual_trial/overhead.mp4) and application captures are from that run. The revised guard also passed the [headless obstacle recheck](../results/grasp_recheck/obstacle/summary.json). The [final camera smoke test](../results/camera_recheck/summary.json) confirmed the live stream after tightening CameraInfo validation.

The staged MoveIt 2.12.4 binary sometimes exits with a segmentation fault during GUI launch shutdown, after the task and interface probe have returned. Disabling MoveIt execution preserves policy ownership of action goals. The planning process still constructs its internal trajectory execution manager, and the observed teardown stack remains an upstream dependency limitation. [Observed log](../results/demo/launch.log) · [Related MoveIt issue](https://github.com/moveit/moveit2/issues/1597)

## Claim boundaries

- The runtime consumes `/object_pose` from the Python localizer. Only the evaluation script reads the Gazebo pose topic. World XML sets initial locations for controlled experiments.
- The custom DLS solver produces task joint targets. MoveIt supplies RRTConnect and geometric collision queries. Gazebo and ros2_control supply the physical simulation and feedback controllers.
- Final collision screening assumes a static fixture snapshot, sampled interpolation, configured joint and controller limits, and a correctly modeled scene. It does not constitute continuous collision detection or collision checking of the carried cube.
- Dynamics uses KDL with box inertias and no payload or finger-branch contribution. All efforts in the numerical benchmark are modeled.
- Geometric curvature and integrated jerk measure different properties. The synthetic optimizer case improved length and curvature while integrated jerk rose from 318.813 to 397.177 rad²/s⁵.
- The camera detects a red cube with known orientation and size in a calibrated workcell. Detection performance is reported per synchronized frame, and repeated frames at one placement are correlated.
- Controller feedback and deadlines are measured with ROS simulation time and monotonic wall time as appropriate. These measurements characterize the executed simulator workload.
- The scenarios demonstrate operation at the documented start positions and scene configurations. Broader reliability remains outside the evidence. The action watchdog and cancellation are implemented. The matrix exercised perception timeouts and malformed action rejection. A forced mid-motion controller timeout remains untested.
