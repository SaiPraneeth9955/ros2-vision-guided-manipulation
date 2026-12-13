# Interview guide

Use the [evidence table](TRACEABILITY.md) and [results](RESULTS.md) for the observed validation.

## 30-second explanation

I built a ROS 2 workcell for a six-axis arm with a parallel gripper and an overhead RGB-D camera. I wrote the C++ FK, Jacobian, numerical IK and path refinement, plus a Python localizer that transforms depth detections into the robot frame. The integration uses MoveIt for route planning and ros2_control for Gazebo execution. I compared the math with KDL and the camera with Gazebo pose telemetry used only during evaluation.

## 90-second explanation

The URDF is the common geometry and limit source for Eigen, KDL, MoveIt and Gazebo. A transform chain gives the tool pose, and joint axes and moment arms form the spatial Jacobian. Damped least squares uses a base-frame SO(3) residual, a step cap and a joint-limit projection. Current joint position is my first seed because nearby seeds converged more reliably in the trials. The Python node synchronizes registered RGB and depth, segments the configured red cube, deprojects with camera calibration and applies TF2 at the image stamp.

For transit, RRTConnect plans a path to the custom IK configuration around MoveIt fixtures. The policy checks the path, shortcuts feasible spans, and refines waypoints. Vertical stages use intermediate Cartesian targets. The controller receives a quintic trajectory with analytically bounded speed and acceleration. The policy checks the gripper's aperture and uses a post-retreat camera detection to verify placement.

## Five-minute walkthrough

1. Open the [URDF](../src/vision_arm/description/arm.urdf.xacro) and [Gazebo world](../src/vision_arm/worlds/workcell.sdf). Explain the six revolute axes, two fingers, solid-box inertia and frame ownership.
2. Open [model.cpp](../src/arm_core/src/model.cpp). Walk through transform order, Jacobian columns, singular values, the mixed metre/radian residual and seed sensitivity.
3. Open [geometry.py](../src/vision_arm/scripts/vision_perception/geometry.py) and [localize](../src/vision_arm/scripts/localize). Cover the color mask, depth encoding, image stamps, optical convention, TF2 and the top-face correction.
4. Open [manipulate.cpp](../src/vision_arm/src/manipulate.cpp). Trace detection, pregrasp, approach, grip, lift, transport, release, retreat and verification. Show where timeouts and rejected goals enter the flow.
5. Open [trajectory.cpp](../src/arm_core/src/trajectory.cpp) and [controller settings](../src/vision_arm/config/controllers.yaml). Explain feasible coordinate updates, sample spacing, quintic timing and feedback. Compare geometric length, duration and jerk.
6. Open the [raw evidence](../results). Discuss what each comparison isolates, the failed trials and which claims the tests support.

## Technical questions

| # | Question | Answer |
|---:|---|---|
| 1 | Why six revolute joints? | A rigid pose has six local degrees of freedom. Reachable poses still depend on geometry, configuration and limits. |
| 2 | Which model owns the geometry? | The expanded URDF is shared by the calculations, TF publisher, Gazebo and MoveIt. |
| 3 | Why an explicit chain? | URDF already gives each joint origin and local axis. The transform chain uses them directly. |
| 4 | What is the transform order? | Apply parent-to-joint origin first, then rotate in the joint frame. Apply the fixed tool transform last. |
| 5 | What is the zero-pose tool position? | The fixture gives (0.734, 0, 0.46) metres in base coordinates with identity orientation. |
| 6 | What is the translational Jacobian column? | The base-frame axis crossed with the vector from the joint origin to the tool. |
| 7 | What is the angular column? | The joint axis expressed in the base frame. |
| 8 | Why a rotation logarithm? | It gives an angle-axis vector for relative rotation and avoids quaternion sign ambiguity. |
| 9 | How did you check the Jacobian? | Use central differences at a one-microradian perturbation and a relative rotation for the angular block. |
| 10 | What does the smallest singular value indicate? | It indicates proximity to losing an instantaneous task-space direction under the chosen metre/radian scaling. |
| 11 | What is the damped update? | Solve (J Jᵀ + λ²I)y = e with LDLT, then use Jᵀy as the increment. |
| 12 | Why increase damping? | It limits weak singular directions, trading correction magnitude for numerical stability. |
| 13 | What limits an IK step? | A step norm cap, bound projection and a backtracking test on the pose residual. |
| 14 | Does local failure prove infeasibility? | It establishes failure under the tested seeds and budget. Beyond-reach fixtures are separately known to be infeasible. |
| 15 | Where does KDL IK run? | KDL LMA provides the offline reference. MoveIt configures a KDL plugin, while the task supplies custom IK joint targets. |
| 16 | How were inertias set? | Use the solid-rectangle formula with each specified mass and geometric dimensions. |
| 17 | What is original in dynamics? | The model interface, parameter consistency checks and experimental comparison around KDL's dynamics solver. |
| 18 | How is the mass matrix checked? | At evaluated poses it must be symmetric and admit a Cholesky factorization. |
| 19 | What effort does the data represent? | A model estimate from KDL, under the listed velocity and acceleration assumptions. The controller reports position and velocity. |
| 20 | How does RRTConnect work? | It samples joint space and attempts to connect trees growing from both endpoints. |
| 21 | What determines collision geometry? | URDF link shapes, SRDF collision exemptions, and fixtures matching the SDF table and post. |
| 22 | How are candidate states checked? | Set joint values on a MoveIt RobotState, update transforms and perform a scene collision query. |
| 23 | Is collision validation continuous? | Sampled checks cover the configured spacing. A thin obstacle between samples can still be missed. |
| 24 | What is the optimization objective? | The sum of squared joint-space edge lengths plus a weighted squared second-difference term. |
| 25 | How are endpoints preserved? | Shortcutting copies the endpoints, and coordinate descent touches only interior waypoints. |
| 26 | How is a bad refinement handled? | Revalidate the baseline at the final spacing and use it only if every check passes. |
| 27 | How are speed and acceleration bounded? | The shared segment time comes from the analytic maxima of the normalized rest-to-rest quintic. |
| 28 | Why stop at knots? | It makes interpolation predictable and keeps the command on the checked straight joint-space segment. |
| 29 | Does lower duration mean lower jerk? | The integrated jerk depends on durations to the fifth power and on how many stops the path contains. |
| 30 | How do you calculate tracking RMSE? | Square each controller-reported joint position error, pool across joints and samples, then take the square root of the mean. |
| 31 | Who owns low-level control? | Gazebo's ros2_control plugin and joint trajectory controller drive the simulated joints. |
| 32 | Which clock is used for deadlines? | Monotonic wall time bounds waiting. Sensor freshness and trajectory stamps use the ROS simulation clock. |
| 33 | Why synchronize CameraInfo? | Depth and RGB need matching dimensions, intrinsics, time and frame before deprojection. |
| 34 | How do pixels become a point? | Multiply pixel offsets from the principal point by axial depth and divide by focal lengths in pixels. |
| 35 | What are the camera axes? | In the optical frame, x points right, y down and z forward. |
| 36 | Why correct the object z? | The depth sensor sees the top surface. The known cube height supplies a center correction in the base frame. |
| 37 | Why take a median? | It limits the influence of residual depth outliers after invalid samples and incoherent surfaces are removed. |
| 38 | Where is ground truth read? | Only in the recorder and evaluation script. The autonomous task receives camera estimates. |
| 39 | How does lost perception affect the task? | It waits for a new valid estimate up to a wall-time deadline before taking a target-dependent action. |
| 40 | How do you detect a grasp? | Intermediate aperture after closing supports contact. The transport and post-release vision checks supply more evidence. |
| 41 | What if two objects are red? | The largest valid component can win. This design is specific to the controlled workcell. |
| 42 | Why use several IK seeds? | Nearby seeds represent incremental motion. A fixed home seed exposes the basin-of-attraction limitation. |
| 43 | What is endpoint Cartesian error? | The Euclidean distance between tool translations reconstructed from the final commanded and feedback states. |
| 44 | What if TF is unavailable? | Reject the measurement and wait for valid, timestamped camera-to-base data. |
| 45 | Is this a learned policy? | The state machine and geometric targets are configured explicitly. OMPL uses sampling during transit planning. |
