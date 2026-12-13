# Engineering notes

## Geometry and numerical methods

The arm uses yaw–pitch–pitch–roll–pitch–roll revolute axes. Its prismatic fingers are outside the six-joint IK chain. Every centroidal inertia is the analytic diagonal inertia of a solid box with the dimensions and mass defined in the URDF.

For joint i the URDF origin is a rigid transformation Oᵢ and the joint-local unit axis is aᵢ. FK composes the transforms Oᵢ Rot(aᵢ,qᵢ) in chain order and post-multiplies by the fixed tool transform. For each base-frame axis zᵢ and origin pᵢ, the geometric Jacobian column is [zᵢ × (p_tool − pᵢ), zᵢ]ᵀ. FK uses the URDF bounds for validation. The Jacobian test computes central differences in position and the rotation log of R(q+h)R(q−h)ᵀ.

IK combines Cartesian translation error and the base-frame rotation logarithm. The DLS step solves (JJᵀ + λ²I)y = e, then uses the increment Jᵀy. The adaptive damping rises as the smallest singular value falls below 0.025 in the mixed-scale Jacobian. Backtracking and projection enforce bounds and reduce the squared residual. The task tests the current configuration and two bent-arm seeds, then rejects solutions in collision. Joint limits and local minima can cause a reachable target to fail with a particular seed.

KDL evaluates M(q), the Coriolis vector and gravity g(q) using (0, 0, −9.81) m/s². The benchmark uses an arm-only KDL chain and omits finger branches and payload inertia. Estimated effort is Mq̈ + Cq̇ + g. Synthetic dynamics inputs use 0.3 rad/s and 0.5 rad/s² for each arm joint. Gazebo's controller position feedback supplies no validated actuator torque signal for this project.

## Planning, refinement and control

MoveIt creates a planning scene with a table and optional obstacle whose dimensions match SDF. OMPL RRTConnect supplies transit paths. Each manipulation approach or retreat instead solves successive tool targets along a Cartesian vertical line, then checks the intervening joint interpolation. Bin and cube geometry are deliberately outside the fixture collision model, so motion near them relies on the defined workspace and physical contacts. The candidate path is screened for bounds and sampled collisions before retiming.

Each coordinate-descent update minimizes the sum of squared edge lengths plus 0.3 times the sum of squared second differences in radians squared. It projects into joint bounds and accepts only a strict local objective reduction with both adjacent edges feasible. The online transit path can also shortcut checked edges. The fallback is a revalidated baseline. This is sampled collision validation with spacing down to 0.00625 rad in joint infinity norm. There is no continuous collision certificate.

For a joint segment, the controller interpolates a scalar quintic 10u³ − 15u⁴ + 6u⁵ with u = t/T. The maximum dimensionless velocity is 1.875 and acceleration is 10/√3. Choose T large enough for both limits on every joint and use zero knot velocities and accelerations. The integral of squared jerk for a segment is 720‖Δq‖²/T⁵. Each waypoint stop increases time and can change jerk even when the geometric cost shrinks.

The position-command JointTrajectoryController executes the timed knots. Its FollowJointTrajectory feedback provides the desired and measured positions used in the tracking metric. The policy owns execution and cancellation, so MoveIt runs with trajectory execution disabled. The task separately checks freshness and limits on joint state and cancels the active trajectory on a wall-time watchdog or operator request.

## Camera and transform ownership

Gazebo sends registered RGB, axial depth and CameraInfo through ros_gz_bridge. The localizer uses bounded timestamp matching, two red HSV hue intervals, connected components and a median of valid near-surface depth. It accepts float depth in metres and uint16 depth in millimetres. Optical coordinates are x-right, y-down and z-forward with X = (u−cx)Z/fx and Y = (v−cy)Z/fy. Transform the point into base_link at the RGB stamp and subtract half the cube height along base-frame z. The method assumes an upright cube, a calibrated overhead camera and synchronized registered images.

Robot State Publisher owns world → base_link → links → tool and finger transforms. Static TF2 broadcasters own base_link → camera_link → camera_optical_frame. The localizer publishes a PoseStamped in base_link. No object TF is necessary. The recorder reads Gazebo pose telemetry in a separate process for comparison.

| Interface | Data or role |
|---|---|
| /clock | Gazebo simulation time |
| /joint_states | JointState from joint_state_broadcaster |
| /tf and /tf_static | Arm geometry and camera calibration transforms |
| /camera/rgb, /camera/depth, /camera/info | Registered Image, Image and CameraInfo |
| /object_pose | Perceived cube center in base_link |
| /perception/overlay, /perception/metrics | Camera annotation and per-frame JSON data |
| /move_action | MoveIt OMPL planning action |
| /apply_planning_scene, /get_planning_scene | Apply fixtures and fetch a scene snapshot |
| /monitored_planning_scene, /display_planned_path | RViz scene and command display |
| /arm_controller/follow_joint_trajectory | Six-joint FollowJointTrajectory action |
| /finger_controller/follow_joint_trajectory | Two-joint FollowJointTrajectory action |
| /task/start and /task/cancel | Trigger services |
| /task/status, /task/metrics, /task/tracking | Policy state, performance records and desired/actual telemetry |

## Policy

Wait for the planning scene and controllers, acquire a fresh cube pose, reject targets outside the configured region, open the fingers, plan and execute approach, descend and close. Check bilateral finger travel and total aperture during initial grasp. During the slower lift and transport, use total aperture and finger travel bounds to accommodate lateral shift. Lower, release, retreat and return home before verifying the cube position from a new image. A stage failure terminates the task and preserves its status. Gazebo contact and friction move the cube through this sequence.
