# Gazebo simulation backend (`sim_gazebo`)

Gazebo Harmonic backend for the mobile manipulator (base + lift + arm + tool), selected with
`hardware:=gazebo` in the description. Package: [`src/simulation/sim_gazebo`](../src/simulation/sim_gazebo).
Everything runs headless (`gz sim -s`, no GPU, no display), so it works in a container.

## Run

```bash
docker build -f docker/Dockerfile --target sim-gazebo -t motion-planner:sim-gazebo .
# The image holds only the system packages (Gazebo, ros_gz, gz_ros2_control), no workspace. Mount
# the sources, build them inside, then source the install space (mobile_manipulator_description,
# sim_gazebo, and for the compliant controller compliant_trajectory_controller + ft_bridge_hardware):
docker run --rm -it -v $PWD/src:/ws/src -w /ws motion-planner:sim-gazebo bash
colcon build --packages-up-to sim_gazebo && source install/setup.bash
ros2 launch sim_gazebo sim.launch.py                                          # headless, joint_trajectory_controller
ros2 launch sim_gazebo sim.launch.py wall_scene:=<wall_scene.json> wall_id:=0 standoff:=0.9
ros2 launch sim_gazebo sim.launch.py controller:=jtac                         # compliant JTAC controller
ros2 launch sim_gazebo sim.launch.py profile:=ur10e_telescopic gui:=true      # gz GUI needs a display
ros2 run sim_gazebo smoke_test.py [--controller jtc|jtac]                     # headless smoke test
ros2 launch sim_gazebo sim.launch.py controller:=jtac ft_conditioner:=true    # force path (see below)
ros2 run sim_gazebo contact_control_test.py                                   # contact test, about 3 minutes
ros2 run sim_gazebo wall_world_gen.py scene.json -o wall.sdf --standoff 0.9   # world only
bash $(ros2 pkg prefix sim_gazebo)/lib/sim_gazebo/run_manager_pass.sh         # coverage planner + manager + MoveIt + JTAC, scored (about 5 minutes)
bash $(ros2 pkg prefix sim_gazebo)/lib/sim_gazebo/run_spray_pass.sh           # non-contact spray pass (about 3 minutes)
bash $(ros2 pkg prefix sim_gazebo)/lib/sim_gazebo/run_multi_stand_pass.sh     # base_motion, plan stands, drive, 9 columns (about 9 minutes)
```

Launch arguments: `profile` (name in `config/profiles` or a path; its `robot.xacro_args`, joint
names, frames and home pose drive everything), `world`, `wall_scene`/`wall_id`/`standoff`, `gui`,
`controller` (`jtc` | `jtac` | `none`), `ft_conditioner` (`true` starts the conditioner and points JTAC at
the sensor `ft_sensor_tcp`), `payload_mass_kg` (initial payload for the conditioner, 0: calibrate),
`ft_filter` (JTAC `ft_sensor.filter_coefficient`), `move_group` (also start MoveIt for planning, hardware `jtac_mock`),
`jtac_position_only` (JTAC claims only the position command interface, see the manager pass),
`base_motion`, `rgb_camera` (+ `rgb_camera_pose`, `rgb_camera_size`, `rgb_camera_rate_hz`), `rgb_camera_frame` (`base` | `world`), `arm_meshes` (default `true`) and `lidar` (+ `lidar_pose` and the `lidar_*` arguments), `depth_sensor` (+ `depth_sensor_pose`, `depth_sensor_noise_m`, `depth_sensor_rate_hz`; the sensors are off by default, see
below). Several containers on one Docker bridge share DDS
multicast: give each simulation its own `ROS_DOMAIN_ID` (or `ROS_LOCALHOST_ONLY=1`), otherwise
another stack's `/robot_description` can reach the gz controller manager.

What starts: gz server, `robot_state_publisher`, the robot spawned from `hardware:=gazebo`,
`ros_gz_bridge` (`/clock`, raw wrench, contacts), `contact_ground_truth`, and spawners for
`joint_state_broadcaster`, `force_torque_sensor_broadcaster` and the chosen controller. The
controller manager lives inside the gz server (`gz_ros2_control`). `jtc` uses
`joint_trajectory_controller`; `jtac` loads `config/jtac_controller.yaml` of
`compliant_trajectory_controller` with joints and frames replaced from the profile and the sensor
`ft_sensor` in frame `ft_sensor_link`. No wrench axis is selected there, so it tracks like a JTC.

## Opt-in: `arm_controller:=cartesian_tracking`

Starts `cartesian_tracking_controller` (`src/control/cartesian_tracking_controller`) instead of the trajectory controller. Default off: with
`arm_controller` empty (the default) `controller:=` decides exactly as before. The controller is spawned under its own
name `cartesian_tracking_controller`, from its own `config/cartesian_tracking_controller.yaml` with `joints` (profile
order, lift first), `kinematics.base` (`frames.base`), `kinematics.tip` (`frames.flange`, not the contact point) and
`tool.xyz` / `tool.rpy` (the flange to tcp offset, the profile's `tcp_xyz` / `tcp_rpy`) replaced from the profile
(`sim_gazebo.profile.cartesian_tracking_overrides`, registered in `config/controllers.yaml`). It claims the velocity command interface and takes a contact pose on
`/cartesian_tracking_controller/reference_pose`; it has no `FollowJointTrajectory` action, so the launch also starts
`trajectory_reference_bridge` (`src/control/trajectory_reference_bridge`), which serves the action and feeds the reference topics.

```bash
ros2 launch sim_gazebo sim.launch.py arm_controller:=cartesian_tracking
MULTI_STAND_ARM_CONTROLLER=cartesian_tracking bash $(ros2 pkg prefix sim_gazebo)/lib/sim_gazebo/run_multi_stand_pass.sh   # one stroke: MULTI_STAND_SPEED=0.01 and the usual MULTI_STAND_* knobs
```

`MULTI_STAND_ARM_CONTROLLER=cartesian_tracking` adds `arm_controller:=cartesian_tracking` to the sim launch and writes
`controller_name: trajectory_reference_bridge` into the manager's parameters (`MULTI_STAND_FOLLOW_ACTION` adds a
`follow_action_name` override). The manager's three interfaces then land on the bridge node: its
`/trajectory_reference_bridge/follow_joint_trajectory` action (the joint trajectory is sampled at the bridge rate, run through forward
kinematics and the same flange to tcp offset as the controller, and published as `reference_pose` / `reference_twist`; goal
tolerance, goal time and cancel as in a standard server, tolerances in task space, see the package README), its
`admittance.selected_axes` parameter and its `target_force_n` topic, which it forwards to the controller as the contact phase and the wanted force.
**Force regulation is off by default** (`force.kp` and `force.ki` are 0): contact strokes run position only, at the planned press depth, with
whatever stiffness the wall and the velocity loop give. The controller has an opt-in normal-force regulator (`docs/ft_sensing.md`, "Normal-force regulation on cartesian_tracking_controller"); it needs `ft_sensor.name` and a gain, and has not been run in this simulator yet. What is wired and checked on the host: the launch argument, the controller and bridge config (the bridge gets the
controller's chain and tool offset), the spawn, the manager names, and the bridge's ROS-free core (13 gtests: sampling, tool
pose and twist against the Jacobian, tolerance, timeout, cancel). Not run in a simulator, and the bridge node itself was not compiled or run
(no ROS on the build host); whether the velocity interface is accepted by gz_ros2_control (open loop from the velocity, see `jtac_position_only`) is untested. Host checks: `test/test_arm_controller_cartesian_tracking.py`.

## The force path (`ft_conditioner:=true`)

```
gz force_torque sensor -> ft_sensor (gz system) -> force_torque_sensor_broadcaster
   /force_torque_sensor_broadcaster/wrench  (raw, ft_sensor_link, includes the payload weight)
 -> ft_conditioner   payload from ~/capture_pose + ~/identify, sign +1, tool offset from TF
   /ft_conditioner/wrench_conditioned  (contact wrench at tcp_link)
 -> ft_bridge_hardware, sensor `ft_sensor_tcp` (block `ft_conditioned_bridge`), biased by ~/target_wrench
 -> JTAC (ft_sensor.name ft_sensor_tcp, frame tcp_link, control frame tcp_link)
```

**How the bridge sits in Gazebo.** `gz_ros2_control`'s resource manager loads every `<ros2_control>` block
of the robot description through its own plugin loader with the base class
`gz_ros2_control::GazeboSimSystemInterface`. A second, non-Gazebo hardware component (the plain
`FtBridgeHardwareInterface`, a `SensorInterface`) is refused: `class ft_bridge_hardware/FtBridgeHardwareInterface
with base class type gz_ros2_control::GazeboSimSystemInterface does not exist`, its interfaces never appear and
JTAC cannot activate (`state interface 'ft_sensor_tcp/force.x' is not available`). Tried and rejected: a second
controller manager (JTAC has to live in the one that owns the joints). Arrangement used: a thin class
`ft_bridge_hardware/FtBridgeSimSystem` (package `ft_bridge_hardware`, built only when `gz_ros2_control` and
gz-sim8 are found) that derives from that base class and forwards lifecycle, `read()` and the state interfaces
to an embedded `FtBridgeHardwareInterface`, so the bridge itself is unchanged (`~/target_wrench` is
`/ft_bridge_hardware_ft_sensor_tcp/target_wrench`). In the description it is a second
`<ros2_control name="ft_conditioned_bridge" type="system">` block for `hardware:=gazebo` only, with the
sensor `ft_sensor_tcp` (the raw sim sensor stays `ft_sensor`) and `source_topic`
`/ft_conditioner/wrench_conditioned`. The block exists whether or not the conditioner runs; without it the
sensor reads minus the setpoint.

## What is modelled

- Joints: lift + six arm joints with the `jtac_mock` interfaces (position and velocity command,
  position, velocity and effort state). The base is pinned to the world through a `world` link
  (static base). The telescopic lift stages (`lift_stage_N_joint`) are declared in the ros2_control block
  with `mimic` / `multiplier` (1/stages) / `offset` params, state interfaces only: gz-sim does not apply the URDF
  `<mimic>`, so without them the stages stayed at 0 while `lift_joint` carried the arm up and the arm base floated
  above the column. Scissor lift linkage joints are not declared yet (they still stay at 0 in Gazebo). Not run in
  Gazebo here; check: move the lift and read `/joint_states`, `lift_stage_*_joint` must equal `lift_joint / stages`.
- F/T sensor: link `ft_sensor_link` sits between the arm flange and the tool, at the flange pose
  (kinematics equal the other backends). The tool hangs behind it, offset by `tcp_xyz` along the
  tool axis. gz `force_torque` sensor on `ft_sensor_joint`, exposed as ros2_control sensor
  `ft_sensor` (`force.*`, `torque.*`) and as `/force_torque_sensor_broadcaster/wrench`
  (WrenchStamped, frame `ft_sensor_link`). The raw gz topic is bridged to `/ft_sensor/wrench_gz`.
- Raw means raw: nothing is compensated or moved to the tcp.
  **Sign convention:** gz `frame=child`, `measure_direction=child_to_parent`: the reading is the
  force and torque the tool side exerts on the arm side, in the sensor axes, about the sensor
  origin. By statics `reading = f_env + m g`, i.e. at rest it is the weight of the sensor body and
  tool (7.85 N for 0.8 kg), in contact it adds the force the environment exerts on the tool. A
  conditioner removes `m g` (and `com x m g`), moves the torque to the tcp with the lever arm
  `tau_tcp = tau - r x f`, and rotates into `tcp_link`. Pressing along tool +z gives `fz < 0`.
- Ground truth: a gz contact sensor on the tool collision, summed by `contact_ground_truth.py`
  into `/ft_sensor/ground_truth_wrench` (WrenchStamped, frame `tcp_link`, the wrench the environment
  exerts on the tool at the tcp). For evaluation only; zero when nothing touches the tool.
  Only the tool collision is counted here; contacts of the other links go to the link contact log (docs/collision_scorer.md).
- Worlds: `wall_world_gen.py` / `sim_gazebo.wall_world` turn `wall_scene.json` (the coverage
  planner's input: wall slab behind the plane, obstacles as boxes `uv_on_wall` x
  `protrusion_max_m`) or a SceneModel YAML (`objects:` box, sphere, cylinder; `contact_surface`
  becomes the wall) into SDF with ground, physics and the force-torque and contact systems.
  `--standoff` yaws the scene so the wall's normal faces the robot, places the plane that far in
  front of the base and the wall's lowest edge on the floor. `--crop-u/--crop-v` limit the wall.
- Friction: mu 0.8 on tool, wall and ground. Inertials come from the description; the sensor link
  adds 0.3 kg with its centre of mass 2 cm out.

## Base motion (`base_motion:=true`)

Default `false`: the base is pinned to the world and the rendered description is identical to before (checked by rendering both).
With `true` the world joint is dropped and the model is driven by two gz-sim systems that already exist, no custom C++:
`VelocityControl` (a `geometry_msgs/Twist` on `/cmd_vel`, bridged by `ros_gz_bridge`) and `OdometryPublisher` (planar,
`nav_msgs/Odometry` on `/odom` and TF `odom -> base_footprint` on `/tf`, bridged). Same ROS interface as the MuJoCo sim.
The wheels stay visual: a flat 0.8 x 0.5 m skid with friction 0.02 under the base keeps it at the right height (the base box floats
5 cm above the floor) and upright. The arm, lift, JTC/JTAC, F/T sensor and the compliant tool tip are unchanged.

```bash
bash $(ros2 pkg prefix sim_gazebo)/lib/sim_gazebo/run_base_motion.sh     # about 1 minute
```

`scripts/base_motion_test.py` (mirror of the MuJoCo one) drives 0.2 m/s until `/odom` says 0.3 m and checks: odom starts at the
origin, frames `odom -> base_footprint`, travel 0.3 m +-0.03, lateral and yaw error below 2 cm / 0.02 rad, TF equals odom,
`odom -> tcp_link` resolves, arm and lift joints hold (< 0.02), raw F/T within 3 N of the resting reading, no drift at rest.
Result: travelled 0.294 m, lateral and yaw error 0.0000, joint deviation 0.0000, F/T change 0.17 N, drift 0.00 mm.
Differences from MuJoCo: `VelocityControl` has no command timeout (a stale `/cmd_vel` keeps driving; send zero), no velocity or
acceleration limits (use `stand_navigator`'s), omni only (the profile `drive_type` is not applied, `vy` is not dropped for
`diff`), and no odom noise. The manager pass with a free base is the multi-stand pass below.

## Drive controller per base profile (`base_controller:=`)

`base_controller:=auto` (or the kind by name) starts the ros2_control drive controller that matches the profile's
`base.drive_type`, or `base_drive_mode:=<mode>` for one of the base modes (omni, diff_turn_in_place, skid, ackermann,
crab, spin). The selection and the parameters live in `sim_gazebo/base_drive.py` (no ROS imports); the per-kind defaults
are in `config/base_drive/*.yaml`; joint names and geometry (`wheel_radius_m`, `track_m`, `wheelbase_m`) come from the
profile `base:` block. The controller is named `base_drive_controller`, its odom TF is off (`enable_odom_tf: false`),
because gz `OdometryPublisher` owns `odom -> base_footprint`.

| Profile `drive_type` / mode | Controller (ros2_controllers) | Status |
|---|---|---|
| `diff` | `diff_drive_controller/DiffDriveController`, wheels `l`, `r` | standard |
| `skid` (4 wheels) | `diff_drive_controller`, left `fl rl`, right `fr rr` | standard; skid slip is not calibrated (`wheel_separation_multiplier` stays 1.0) |
| `omni` (mecanum) | `mecanum_drive_controller/MecanumDriveController`, wheels `fl fr rl rr` | standard; input is a `TwistStamped` on `~/reference`. An `omni` profile that is not mecanum (swerve, the abstract `generic_base`) does not fit it |
| mode `ackermann` | `ackermann_steering_controller/AckermannSteeringController`, steer `fl fr`, drive `rl rr` | standard, front steering only: it does not drive a rear-steered chassis |
| `4ws` (drive_type), mode `crab`, `spin` | none | no standard controller; needs a custom controller or the vendor driver (Ranger Mini) |

Docs: [diff_drive_controller](https://control.ros.org/jazzy/doc/ros2_controllers/diff_drive_controller/doc/userdoc.html),
[mecanum_drive_controller](https://control.ros.org/jazzy/doc/ros2_controllers/mecanum_drive_controller/doc/userdoc.html),
[ackermann_steering_controller](https://control.ros.org/jazzy/doc/ros2_controllers/ackermann_steering_controller/doc/userdoc.html).

The description keeps `fixed` wheel joints by default (existing sims are unchanged). With `base_controller:=...` the launch
sets the description's xacro arg `actuated_wheels` for the picked kind: `true` makes the wheel joints `continuous` (axis y;
`l r` on two-wheel bases, `fl fr rl rr` on four-wheel ones), `steering` (ackermann, four-wheel bases) also adds revolute
`fl_steer_joint` / `fr_steer_joint` (axis z, +-0.6 rad) in front of the front wheels. The ros2_control block gets a velocity
command (position/velocity state) per traction wheel and a position command per steering joint, for every hardware except
`real`. The same arg works by hand: `xacro mobile_manipulator.urdf.xacro base:=mir100 actuated_wheels:=true`. The launch still
stops with a message when the profile has no standard controller, when `wheel_radius_m` / `track_m` / `wheelbase_m` are
unset, or when the base's wheel layout lacks the joints (a four-wheel controller on a two-wheel base). Not covered: the base
is still pinned to the world unless `base_motion:=true`, wheel/ground friction and mecanum roller friction are not
modelled in the description, and the parameter names were read from the `ros2_controllers` headers installed on the dev
machine (Humble backport 2.54.1), not from a Jazzy build. Nothing here has been run in a simulator.
Tests: `test/test_base_drive.py` (selection per profile, parameters, yaml/launch consistency; no sim) and, in the description
package, `test/test_actuated_wheels.py` (xacro expansion per kind, joint names against base_drive, ros2_control interfaces, check_urdf).

## Gravity check

`ros2 run sim_gazebo gravity_check.py` starts the sim, drives home and a few poses through the joint trajectory
controller, and compares the effort Gazebo reports for each joint at rest with the torque from
[`gravity_core`](../src/control/gravity_core/README.md) for the same URDF. Exit code 0 when every joint is within
`--tol` (default 2 N m or N). The telescopic stages are compared as outputs of their own, because Gazebo reports the
lift joint alone. Result and numbers: [gravity_compensation.md](gravity_compensation.md).

## Effort interfaces (`arm_controller:=joint_impedance`, opt-in, never run in Gazebo)

`joint_impedance_controller` writes `<joint>/effort`. By default the Gazebo ros2_control setup exposes position and velocity
commands only, and nothing here changes. The opt-in path:

```bash
ros2 launch sim_gazebo sim.launch.py arm_controller:=joint_impedance
```

What it does, all of it config, none of it exercised in a simulator:

1. Launch sets the xacro argument `gz_arm_effort:=true` (read by `mobile_manipulator.ros2_control.xacro`, honoured for
   `hardware:=gazebo` only). Every arm joint then declares the `effort` command interface and **no** position or velocity
   command (a joint is claimed by one command type at a time in the controller manager's resource model, so this is a mode,
   not an addition). State interfaces are unchanged (position, velocity, effort). The lift joint keeps position and velocity,
   and has no controller in this mode.
2. `config/controllers.yaml` registers `joint_impedance_controller/JointImpedanceController` next to the other controllers.
3. The launch file spawns it with the controller's own `config/joint_impedance_controller.yaml`, overriding `joints` (arm
   joints of the profile, no lift), `effort_limits` (read from the rendered URDF joint limits; a joint without one is an
   error), `kinematics.base` / `kinematics.tip` (profile `arm_base` and `flange`) and `bias.source: none`. `kp` / `kd` are the
   example gains when the example has one value per arm joint, else 3 x and 0.3 x the effort limit.
4. The optional posture term (`posture.enabled`, default false) is sized to the arm joints from the profile home pose when
   its vectors are empty or mismatched.

Not done, and they matter for a first run: no gravity bias is published, so with Gazebo gravity on the arm sags under
PD-only control (feed `~/bias` from `gravity_core`, or switch gravity off for the arm links as a quick test); no joint damping
or stability tuning for the implicit physics step at the control rate; no hold-a-pose-then-step-`~/target` test and no
comparison against the MuJoCo effort mode. Which of this holds in Gazebo is unknown until someone runs it.

## Depth sensor (`depth_sensor:=true`)

Default `false`: nothing is added. With `true` the description gets `depth_sensor_link` (on `base_footprint` at
`depth_sensor_pose`, default `0.1 0 1.15 0 0 0`, x forward) with a gz-sim `depth_camera` (96 x 64, 60 degree horizontal field of view,
0.1 to 5 m, `depth_sensor_rate_hz` 5, optional Gaussian range noise `depth_sensor_noise_m`), the launch file adds the `Sensors` system
(ogre2) to the world, and `ros_gz_bridge` publishes the gz point cloud as `sensor_msgs/PointCloud2` on `/depth_sensor/points`
in frame `depth_sensor_link` (TF from `robot_state_publisher`). The cloud is organised (96 x 64) with NaN for rays that hit nothing.
This is a rendered depth image: it sees every visual in the world (wall, obstacles and the robot's own links), unlike the MuJoCo
ray cast against scene geoms. Headless rendering works in the `sim-gazebo` image with no display and no GPU: gz prints "Unable to open
display ... Trying to run in headless mode" and renders in software (about 6144 points per scan at 5 Hz, no problem seen).

## Lidar (`lidar:=true`)

Default `false`: nothing is added. With `true` the description gets `lidar_link` (on `base_footprint` at `lidar_pose`, default
`0.45 0 0.2 0 0 0`) with a gz-sim `gpu_lidar` (`lidar_angle_min_deg` -135, `lidar_angle_max_deg` 135, `lidar_angle_increment_deg` 0.5, so
541 samples, `lidar_range_min_m` 0.05, `lidar_range_max_m` 10, `lidar_rate_hz` 10, optional Gaussian `lidar_noise_m`), the launch file adds the
`Sensors` system to the world and `ros_gz_bridge` publishes `sensor_msgs/LaserScan` on `/scan` in frame `lidar_link` (TF from
`robot_state_publisher`). Like the depth camera it is rendered, so it sees every visual in the world. Headless works in the
`sim-gazebo` image with no display and no GPU (ogre2 in software): about 9.9 Hz, 541 rays, nothing else needed. In the empty world the
sensor on the front face of the base returns `inf` on every ray, so the robot does not hit itself at that mount. No dropout option
here, and gz prints a harmless warning that `gz_frame_id` is not in the SDF schema (the same as for the depth camera).

`platform:=<profile or base name>` fills the lidar and depth arguments and the two link / frame names (`gz_lidar_frame`,
`gz_depth_frame` in the xacro) from that platform's `sensors:` suite; arguments you pass still win. See
[base_catalog.md](base_catalog.md#feeding-a-suite-to-the-simulators).

`scripts/run_lidar_stop.sh` is the obstacle-stop check: empty world, a 0.3 x 0.6 x 0.6 m box with its face at x = 1.45 m, the base sent 3 m
ahead through `navigate_to_stand` with `obstacle_scan_topic:=/scan` (`LIDAR_STOP_LIDAR=0` leaves the lidar and the topic off).
Results are in the changelog. Without the lidar the base hits the box, gz pushes it back and the navigator ends with `NAVIGATION_STUCK`.

```bash
bash $(ros2 pkg prefix sim_gazebo)/lib/sim_gazebo/run_depth_wall.sh      # needs wall_detector and coverage_planner too
```

`run_depth_wall.sh` starts the sim with the smoke wall world (front face `x = 0.915` in the world and `base_footprint`; the tcp
plane is 0.98), `wall_detector` and the coverage planner nodes, then `scripts/depth_wall_test.py` checks the cloud (frame, points,
median sensor-frame x equal to the wall distance), the fitted plane (normal within 1 degree, plane within 1 cm at the visible corners and
centre, extent), and that the coverage planner accepts the written scene. Result with 3 mm range noise: 6144 points,
median x 0.8150 m (wall at 0.8150), normal error 0.008 degrees, plane error 0.08 mm, rms 2.99 mm, extent 0.95 x 0.64 m, coverage plan 14 waypoints
and 1.02 m^2. At the home pose the fit is clean (the robot does not block the view); an arm raised in front of the sensor would appear in the cloud and is not filtered.

## IMU (`imu:=true`)

Default `false`: nothing is added. With `true` the description gets `imu_link` (on `base_footprint` at `imu_pose`, default `0 0 0.1 0 0 0`) with a gz-sim
`imu` sensor at `imu_rate_hz` (100), the launch file adds `gz-sim-imu-system` to the world and bridges `/imu` to `sensor_msgs/Imu`. Noise and bias are
off; `imu_gyro_noise`, `imu_gyro_bias`, `imu_accel_noise`, `imu_accel_bias` switch them on (Gazebo's gaussian `<noise>`, bias drawn once at start). The
gz covariance fields stay 0. Used by the opt-in EKF, `localisation:=true` ([localisation.md](localisation.md)); `worlds/room.sdf` is the closed room that run uses.

## Colour camera (`rgb_camera:=true`)

Default `false`: nothing is added. With `true` the description gets `rgb_camera_link` (on `base_footprint` at `rgb_camera_pose`,
default `0.0 -2.4 1.6 0 0.11 1.38`: 2.4 m to the right of the base, looking at the wall in front of the arm), a gz-sim `camera`
(`rgb_camera_size` default 1280 x 720, 60 degrees, `rgb_camera_rate_hz` 2) and the launch file adds the `Sensors` system (ogre2,
software rendering, no display) and bridges `/rgb_camera/image` (`sensor_msgs/Image`, rgb8). The camera is fixed to the base, so
after a base move it moves with it (a multi-stand run with stills showed this: the base drives toward the wall and the camera ends up against it, every later frame is a blank wall) (`rgb_camera_frame:=world` below fixes this). `scripts/capture_still.py OUT_DIR --every S --count N` writes PNGs (no imaging library).
`GZ_PASS_STILLS=N` in the pass scripts turns the camera on and runs it.

`rgb_camera_frame:=world` (also `GZ_PASS_CAMERA_FRAME=world` in the pass scripts) makes the camera a static model in the world at
`rgb_camera_pose` (now a world pose), so it stays put while the base drives: the multi-stand pass can be filmed (the default `base`
keeps the old behaviour). The default pose `0 -2.4 1.6 0 0.11 1.38` is 2.4 m to the right of the spawn point; for a 0.9 m patch
starting at y = 0.3 a pose further back may be wanted. Rendering was checked only through the generated world (unit tests), not
filmed in a run.

### Filming a run (`MULTI_STAND_FILM=1`)

Opt-in, headless, no GPU needed beyond what the colour camera already uses (ogre2 software rendering). Chosen over replaying
joint states in another renderer because the film is then the Gazebo scene itself (wall, room, contacts of the real physics), and the camera,
bridge and PNG writer already exist (`capture_still.py` ran in the sim image); nothing new has to load the URDF meshes elsewhere.

`MULTI_STAND_FILM=1 run_multi_stand_pass.sh` turns the camera on as a static world camera (`rgb_camera_frame:=world`, 960 x 540, 2 Hz,
default pose `-2.6 -1.8 2.0 0 0.18 0.62`: back and to the right of the spawn point, looking at the middle of the patch; `GZ_PASS_CAMERA_POSE`
overrides it, `GZ_PASS_FILM_SIZE`, `GZ_PASS_FILM_EVERY`) and starts `film_record.py`, which keeps one frame per
`GZ_PASS_FILM_EVERY` sim seconds (default 2, taken from the image stamp, so a slow real-time factor does not change the film) as
`OUT/run_film.frames/NNNNN.png` and writes `OUT/run_film.json` (frame list with sim times) when the pass ends. PNG, zlib only: the sim
image has neither ffmpeg nor an imaging library. A 960 x 540 PNG is a few hundred kB, so a long pass is some hundreds of MB; delete the frames after encoding.

Turn it into video on a host with ffmpeg (ROS-free):

```bash
film_encode.py OUT/run_film.json --out run.mp4 --gif run.gif      # mp4 at 12 fps (x24 real time with the default 2 s), gif 560 px, 6 fps
```

The gif shrinks palette, then frame rate, then width until it is at most `--gif-max-mb` (default 4). `docker/tools/media_gate.py RUN_DIR` prints PASS only for a run whose `verify_result.json` has `passed_overall` true,
`coverage_percent` >= 80 (`--min-coverage`) and a `collisions` block with `count` 0, `verified` true and `unmeasured` empty
(entries accepted one by one with `--allow-unmeasured NAME`, default none). A missing block fails (not proven collision-free), and a FAIL
prints every reason, including the scorer's `unverified_reasons`. Use it before a film goes into the README.

Not verified: no pass has been filmed yet. The default camera pose was worked out by hand from the wall (x 0.915, patch from
y 0.3) and the spawn point, not checked in a frame (the arm and the base may be partly out of view or occluded by the wall at the
far stands; adjust `GZ_PASS_CAMERA_POSE`). The frame size, the ogre2 render cost at 2 Hz during a full pass (it may slow the sim's real-time
factor) and the disk use are not measured. The frame path (`film_record.py`) has no unit test (it needs rclpy and a camera);
`film_encode.py` and `media_gate.py` have.

**`arm_meshes` (default `true`).** gz resolves the description's `model://ur_description/...` URIs through `GZ_SIM_RESOURCE_PATH`;
the launch file now adds the `ur_description` share to it by default (a warning if the package is missing). Before, gz could not
find the UR meshes (an error per link), so the arm had NO visual and NO collision geometry (only the lift, the sensor link and the
tool existed) and every earlier Gazebo number in this document was measured that way. `arm_meshes:=false` (`GZ_PASS_MESHES=0`)
restores that. With the meshes the physics differ (arm collision, arm self-collision, real link shapes), see the spray and multi-stand
tables for the effect on the passes.

## Tests

```bash
colcon test --packages-select sim_gazebo     # generator (9) and hardware:=gazebo rendering (6, incl. base_motion / depth_sensor off by default), no gz needed
ros2 run sim_gazebo smoke_test.py            # gz server, spawn, trajectory, wall contact (about 2 minutes)
```

The smoke test (profile `generic_6dof_telescopic`): gz up and `/clock` advancing, home held under
gravity, a trajectory home to a pose with the tool pointing at the wall (checked against forward
kinematics of the rendered URDF) with `/joint_states` within 0.03 rad, a second trajectory 3.5 cm
into the wall, then the raw wrench is converted with plain math (payload weight, lever arm,
rotation) and compared with the ground truth: force within 3 N or 15 percent, torque within
0.5 Nm or 20 percent. Observed: force difference 0.05 N of 209 N, torque 0.00 of 9.3 Nm.

## Contact-controlled test

`ros2 run sim_gazebo contact_control_test.py` (starts the simulation itself, `--no-launch` to use a running one).
Steps and results (profile `generic_6dof_telescopic`, wall 0.9 m in front of the base, tool contact at tcp x = 0.965 m):

1. **Calibration** of the conditioner with six still, contact-free wrist poses (`~/capture_pose`, `~/identify`):
   mass 0.8003 kg (URDF inertials 0.8000), centre of gravity (0, 0, 0.0075) m (known 0.0075), bias zero, fit
   residual 0.0000 N. In free space the conditioned wrench is then 0.000 N / 0.0000 Nm.
2. **Conditioned vs ground truth in steady contact** (JTAC with no wrench axis selected and its default 0.1 m
   offset clamp, tool pressed 5 mm and 35 mm past the wall; with the rigid tool the ground truth was about 108 N
   along the tool at both depths (with the compliant tip of step 3: 8.0 N at 5 mm, 105.6 N at 35 mm, where the tip is on its stop), 120 N lateral
   from friction and a contact torque of about 11 Nm about the tcp, so the lever-arm and payload terms are both
   exercised): force error |dF| mean 0.001 N (max 0.002) at 5 mm and 0.005 N (max 0.011) at 35 mm; torque error
   |dT| mean 0.0002 Nm (max 0.0005) and 0.0010 Nm (max 0.003). The checks gate the mean with 1 N and 0.2 Nm; the
   maxima are printed, not checked.
3. **Force control with the tool-z admittance axis** (target 10 N through `~/target_wrench`, K 300 N/m, mass 8,
   damping ratio 6, offset clamp 3 mm, approach 2 mm/s, reference 5 mm past the wall): **held with the compliant tool
   tip, not with the rigid one.** Ground-truth force over the last 4 s of the 8 s hold (`--require-hold` makes it a
   check):

   | tool                                            | mean   | std    | max (last 4 s) | peak since approach | in contact |
   |-------------------------------------------------|--------|--------|----------------|---------------------|------------|
   | rigid (before)                                  | 163.9 N | 120.6 N | 466 N          | 680 N               | 84 percent |
   | spring tip 5 N/mm, reference at the wall        | 8.43 N | 0.00 N | 8.43 N         | 8.8 N               | 100 percent |
   | spring tip 5 N/mm, reference 2 mm past          | 8.93 N | 0.00 N | 8.93 N         | 9.1 N               | 100 percent |
   | spring tip 5 N/mm, reference 5 mm past (default)| 9.69 N | 0.00 N | 9.69 N         | 9.7 N               | 100 percent |
   | spring tip 20 N/mm, reference 5 mm past         | 10.94 N | 0.00 N | 10.94 N        | 11.1 N              | 100 percent |

   (one run each; the simulation is deterministic, so the standard deviation is the numerical resolution of a
   settled contact, not a measured noise level). MuJoCo holds 10.13 N, std 0.03.
   **Why it was not held:** the rigid tool on a servo joint meets the wall with an effectively infinite stiffness
   (about 108 N for a position hold 5 mm and 35 mm past the wall, 209 N with plain trajectory control), so the
   force loop sees either 0 N or hundreds of newtons within a fraction of a millimetre of travel, and the tool
   bounces about 3 mm at 2 Hz. Gains from K 100 to 300 N/m, mass 8 to 1e5 kg, damping up to 1e7 Ns/m, approach
   speeds, low-pass filters and offset clamps from 3 mm to 0.1 m had no effect (earlier sweeps, not in the
   committed script). With 5 N/mm of real compliance the same controller, with unchanged gains, settles.
   **Compliant tip** (`urdf/gazebo_tags.xacro`, parameters `tip_stiffness` 5000 N/m, `tip_damping` 100 Ns/m,
   `tip_travel` 20 mm): the tool's collision moves from `tool_mount_link` to `tool_tip_link`, a side branch on a
   prismatic joint along the tool axis (`tool_tip_joint`, `implicitSpringDamper`, spring reference at the rest
   position, the wall can only push it back). The tcp stays on the rigid `tool_mount_link`, so kinematics and the
   controller are unchanged; the generic tool takes `collision:=false` for `hardware:=gazebo`. The contact
   sensor and the ground-truth wrench now read the tip. In steady contact the force follows
   k_tip (F_t + K e)/(K + k_tip) where e is the reference penetration, as for the MuJoCo wall; the reference
   pose therefore sets how close to the target the force settles (8.4 N at the wall, 9.7 N at 5 mm past the
   wall). The residual (0.3 to 1.6 N) is the admittance spring acting on the reference offset; it was not tuned further.
   **Bump stop** (`stop_stiffness` 50 N/mm, `stop_damping` 500 Ns/m, `stop_travel` 5 mm): `tool_tip_link` now hangs off a
   second, stiff and short prismatic stage (`tool_tip_stop_joint`, link `tool_tip_stop_link`, 10 g) in series behind the soft one,
   so beyond the 20 mm travel the force rises 50 N per mm instead of the joint limit stopping the tool at once (a joint limit alone
   is rigid). It adds 10 g to the payload (the conditioner identifies 0.8703 kg against 0.8500 in the URDF, check tolerance 0.02 kg).
   Effect measured in the multi-stand pass: none on the peaks (see there). Overpressing past the tip travel (35 mm past the wall in step 2)
   gives about 106 N, as before. With 20 N/mm the hold is at 10.94 N, but the conditioned-vs-truth check at 35 mm failed
   (107 N difference, the hard-stop contact; not investigated), so 5 N/mm is the default.
4. **Release:** target to zero, disengage, retreat to the standoff: ground-truth force 0.000 N after the retreat.


## Manager pass (the real pipeline)

`scripts/run_manager_pass.sh` is the Gazebo twin of `sim_mujoco/scripts/run_manager_pass.sh` (same steps, same ready
pose, same contact region): the sim (`profile:=ur10e_telescopic controller:=jtac jtac_position_only:=true
ft_conditioner:=true move_group:=true`, wall world from `test/data/smoke_wall_scene.json`) comes up headless, the coverage
planner plans the contact region (`test/data/wall_pass_coverage_scene.json` with `walls.pcd` beside it, tool
`contact_wiper`, `tool_frame_yaw_deg` -90, swath 0.14 m), `world_model_loader_node` puts the whole 2 m x 2 m wall into
MoveIt's scene as an octomap, the arm goes to the ready pose (`ready_pose.py`, the MuJoCo smoke test's FREE pose), and
`manipulation_manager` (`controller_name combined_arm_lift_controller`, wall `[1, 0, 0]`, `dock_at_stroke_start`, 10 N,
0.01 m/s, `hardware:=jtac_mock`, `profile:=ur10e_telescopic`, `use_sim_time` true: Gazebo has a `/clock`) docks, presses,
strokes and retracts per column. `record_run.py` records the tool point and the ground-truth force; `score_run` scores it.
Outputs and logs go to `MANAGER_PASS_OUT` (default `/tmp/manager_pass`); `MANAGER_PASS_SPEED/PRESS/TARGET/SWATH/TOOL_YAW`
and `MANAGER_PASS_LAUNCH_ARGS` override the defaults.

Geometry: the tool tip ends 6.5 cm short of the tcp, so the world wall is at x = 0.915 while the plane the coverage
planner, the octomap and the scorer use is where the tcp touches it, x = 0.98 (the same numbers as the MuJoCo pass).

Status: the pass runs end to end and the scorer passes (exit 0): all three columns dock, press, stroke and retract
(`done=3 failed=0`), coverage 0.93 (865 of 930 cells), peak force 16.8 N, RMS error 2.14 N against the 10 N target, in-band
(+-1.5 N) 0.85, about 190 s of sim time. Runs vary a little (three other runs of the final configuration: RMS 1.6 to 1.9 N,
in-band 0.86 to 0.91, peak 15.9 to 18.1 N, coverage 0.93 each time). Ground-truth force is the compliant tool tip's
(`/ft_sensor/ground_truth_wrench`), the tool point comes from TF.

What it took, beyond the MuJoCo lessons (wall octomap, tool roll, `dock_at_stroke_start`, `press_settle_s`, swath, stale
coverage file, zero force target before disengage):

- **The wall in MoveIt must be the whole wall.** With only the contact patch as an octomap, free-space moves (OMPL
  `prime_continuity`) swung over the patch edge (z up to 2.7 m) and hit the real wall top at 684 N.
- **`jtac_position_only`** (a launch argument, off by default). With both JTAC command interfaces (position and velocity),
  gz_ros2_control drives the joints from the velocity feed-forward and ignores the position command (open loop), so a
  moving reference was tracked far behind: the 0.01 m/s stroke ended 8 cm short, the dock 20 cm short, coverage 0.88.
  With the position interface only the same pass reaches coverage 0.93. The cost: gz_ros2_control's position loop has a
  gain of 0.1 /s (10 s time constant), so the arm settles slowly (the ready pose needs about 20 s; the calibration poses of
  `contact_control_test.py` do not settle in its 5 s moves and fail, so it keeps the default). A gain of 10
  (`position_proportional_gain`) makes the joints stiff and the contact bounces (8 kN peaks); the soft loop is part of
  why the contact holds. The manager passes now set the gain to 2 (`position_gain:=`, see "Cause found" below); 0.1 left the arm behind the plan.
  Not fixed: a properly tuned joint model.
- JTAC's Cartesian offset clamp (3 mm instead of the default 0.1 m) made no difference to this pass and is not used.
- The tool roll is -90 degrees because the UR10e ready pose has the same roll as in MuJoCo; the generic 6-DOF profile
  (smoke test pose, wrist roll -46.4 degrees) also ran end to end but its ACM only has adjacent pairs, and
  OMPL-chosen configurations then collided in the manager's Cartesian planner in some runs, so the pass uses the UR10e.

## Spray pass and multi-stand pass (parity with MuJoCo)

Both reuse the MuJoCo flow with Gazebo helpers (`scripts/gz_pass_common.sh`, the twin of `manager_pass_common.sh`);
`shift_wall_scene.py` and `execute_coverage_client.py` are copies of the MuJoCo ones (nothing simulator specific in them).
All runs: headless, UR10e, `jtac_position_only`, one run at a time, `ROS_DOMAIN_ID` 191 to 197, the host loaded by other work
(load average 8 to 22). The geometry difference to MuJoCo that matters: the world wall is at x = 0.915 but every plane the
planner, the octomap and the scorer use is x = 0.98 (the spring-loaded tool tip ends 6.5 cm short of the tcp), so a spray nozzle
"0.30 m from the wall" is 0.365 m from the real wall in Gazebo.

**Spray** (`scripts/run_spray_pass.sh`, about 3 minutes). `ready_pose.py --joints ... --planned` is the MP_READY seed (a MoveIt-planned,
collision-checked move to the first stroke's arm configuration, velocity scale 0.3, same joints as MuJoCo); `ready_pose.py` got
`--joints/--planned/--scale/--settle` for it. `record_run.py` records the valve (`/tool/valve`) as the `active` column.
Seed, 20 degree cone, 0.30 m stand-off, 0.05 m/s, 20 percent overlap, `score_run --no-contact`:

| run | coverage | thickness CoV | peak force | notes |
|---|---|---|---|---|
| a | 1.000 (930/930) | 0.56 | 0.0 N | 3 columns done, 89 s |
| b | 1.000 | 0.53 | 0.0 N | 98 s |
| c | 1.000 | 0.55 | 0.0 N | 102 s |
| camera on, no meshes | 1.000 | 0.92 | 0.0 N | the seed ended at z 0.77 instead of 1.4 (the arm had not settled), the first stroke started from a worse arm configuration |
| arm meshes + camera (1) | 1.000 | 0.47 | 0.0 N | different physics (arm collision), see above |
| arm meshes + camera (2) | 0.581 (540/930) | 1.76 | 0.0 N | scorer fails; 125 s, 3 columns reported done; not investigated (the stills are from this run) |
| run killed | - | - | - | hung: the manager's first plan went on, JTAC reported "Cartesian offset diverged (0.5 m)" every few seconds and the goal never finished; seen once in 6 runs, the host was running a second simulation |

Pass rate: the 4 runs without meshes pass (3 plain, 1 with the camera on); with the meshes 1 of 2 passes; 1 further run hung (7 attempts). MuJoCo: coverage 1.0, CoV 0.52. Gazebo
matches in the three plain runs. The CoV is a property of the stroke spacing and the speed, the valve was open 346 to 594 samples.

**Re-measured with `arm_meshes` on (now the default), idle host, built from this branch (`fix/gazebo-build-tip`):**

| run | coverage | thickness CoV | result | what happened |
|---|---|---|---|---|
| 1 | 0.920 (856/930) | 0.80 | passes | 142 s |
| 2 | 0.573 | 1.16 | fails | the manager's first free-space plan (`prime_continuity`) was refused by MoveIt ("collision truncation" octomap vs `arm_wrist_2_link` / `arm_forearm_link`), JTAC logged "Cartesian offset diverged" 53 times |
| 3 | 0.000 | - | fails | same refused plan, 24 JTAC divergences, 73 s |
| (stray run, log lost) | 0.484 | 1.73 | fails | |

1 of 3 (1 of 4 counting the stray run) against 4 of 4 without meshes.

**Root cause and fix (this branch).** Not the manager, not the SRDF and not the wall octomap margin. Traced with the joint states and
link poses of a seed move in the sim: the seed is a MoveIt plan of 4.1 s (velocity scale 0.3), but gz_ros2_control's position loop
under `jtac_position_only` has a 10 s time constant (gain 0.1 /s). The joints therefore do not follow the planned path: all of them
converge exponentially on the goal, i.e. the arm goes along a joint-space straight line from the stowed pose, which MoveIt never
checked. That line takes the wrist (`arm_wrist_1/2_link`) over the wall at z 2.06 to 2.1 m, the wall is 2.0 m tall with its front at
x = 0.915; with the meshes the arm has real collision, so the wrist comes to rest on the wall top (wrist 1 at x 1.10, z 2.09) and
elbow / shoulder_lift / lift stay 0.5 to 1.2 rad off the seed (tcp (0.79, 0.27, 2.28) instead of (0.68, 0.25, 1.26)). The manager's
first plan (`prime_continuity`, a joint goal to the live state) then starts in collision with the wall octomap (plane x = 0.98,
z up to 2.0) and `CheckStartStateCollision` refuses it; whether the arm slides off the wall top or not decides pass or fail (hence
0.92 / 0.57 / 0.0 and the random JTAC "Cartesian offset diverged": the controller is told to hold a reference the arm cannot reach).
Without the meshes the arm passes through the wall top, which is why it never showed. The geometry mismatch (octomap at 0.98 against
the wall at 0.915) is not the cause: the converged arm is clear of both. The seed plan is now 27 s (`SPRAY_PASS_SEED_SCALE`, default
0.04, 270 points): the arm follows it, the seed is reached to 1 mrad (tcp 0.68, 0.25, 1.26) and the first plan is accepted.
Collision checking, the ACM and the scene are unchanged. Baseline with the old scale on the same build (3 more runs): coverage
0.988 (passes, 83 JTAC divergences), 0.805 (fails), and one failed diagnostic run, all with the refused first plan.

**Re-measured, meshes on, 27 s seed, idle host (4 runs, 4 containers in a row, `ROS_DOMAIN_ID` 71 to 74):**

| run | coverage | thickness CoV | result | notes |
|---|---|---|---|---|
| 1 | 0.919 (855/930) | 0.55 | passes | 202 s, 38 JTAC divergence warnings |
| 2 | 1.000 | 0.57 | passes | 147 s, 3 warnings |
| 3 | 1.000 | 0.62 | passes | 198 s, 54 warnings; 884 N ground-truth peak while the valve was closed (a retract touched the wall) |
| 4 | 0.963 | 0.65 | passes | 159 s, 26 warnings |

4 of 4 pass (the scorer's limit is coverage 0.9), against 1 of 3 before, no refused plan in any run (the old seed on the same build:
0.988 / 0.805 / failed). Run 1 and run 4 sit near the 0.9 limit, so the margin is thin. What is left: the JTAC "Cartesian
offset diverged" warnings still appear (they start during the seed move itself, the arm lags the reference by far more than the
controller's offset clamp, and none of the 4 runs failed on them), and the 0.9 coverage floor is hit with only 6 percent to spare once.
The MuJoCo twin is coverage 1.0.


**Multi-stand** (`scripts/run_multi_stand_pass.sh`, 0.9 m patch from y = 0.3, `stand_max_span_m` 0.5, two stands, 9 columns,
about 9 minutes, `base_motion:=true`, contact pass at 10 N). The reachability map is built once (`STAND_MAP`). The Gazebo world wall
is the stock 3 m wall centred on the robot (the generator always centres the wall), its one obstacle moved out of the patch.

Env knobs, the same names and defaults as the MuJoCo script (the header of each script lists them; `docker/tools/tests/test_multi_stand_script_parity.py`
checks that the header and the variables the script reads agree in both): `MULTI_STAND_DOUBLE_PASS` (default `false`, every strip once;
`true` = up and back down, passed to the coverage demo as `double_pass`), `MULTI_STAND_REACH_FRACTION` / `MULTI_STAND_ARM_REACH` /
`MULTI_STAND_LIFT_STROKE` (manager `dock_ik_reach_fraction` 0 = off, `dock_ik_reach_m` 1.3, `dock_ik_lift_max_m` 1.5; the fraction needs
`MULTI_STAND_DOCK_IK_CONTINUITY=true`), `MULTI_STAND_MIN_CLEARANCE` (reachability node `stand_min_clearance_m`, 0 = off),
`MULTI_STAND_COVERAGE_EXTRA`, `MULTI_STAND_TOOL_YAW`. Both scripts end with one line `multi_stand knobs: sim=... patch_z=... double_pass=...`
so a run's output says which knobs it used.

Whole wall in MoveIt's scene: `MULTI_STAND_FULL_WALL_SCENE` (default 1; 0 = the old patch-only scene). `shift_wall_scene.py` also writes
`walls_scene.pcd`, the Gazebo world wall's whole face (the shifted / widened / tall `smoke_wall_scene.json` extent: y over the full wall width, z 0 to
the top, 2 m stock or `hi + 0.3` m for `MULTI_STAND_PATCH_Z`) on the tool's contact plane x = 0.98 with a 0.01 m grid (the octomap resolution; a
coarser grid leaves gaps), and the manager's stand-arrival `world_model_loader_node` and the first scene load use it. Reason (run files,
`gazebo-final-onewall`, `gazebo-onewall-main1`, `w1-gz-onewall-names`): the planning scene only knew `walls.pcd`, the contact patch (y 0.25..1.25, z
0.95..1.35), so OMPL free-space approaches to the first column of every stand swung the tool (z about 2.07, x 1.06) through wall MoveIt did not know
and dragged it down to the dock: 1.2 to 18 kN peaks. `walls.pcd` (coverage planner observed mask, reachability, scoring) and the cuRobo world
(box limit) are unchanged. The same idea as MuJoCo's `walls_sim.pcd` (`sim_mujoco/scripts/shift_wall_scene.py`, `sim_wall_pcd`), without its curtain.
Offline tests only (`test_wall_scene_pcd.py`); NOT run in Gazebo. The cloud is at x 0.98, the world face is at 0.915 (the tool's contact plane, as the patch).

Tall wall: `MULTI_STAND_PATCH_Z="0.6,2.0"` moves the patch (coverage scene, `walls.pcd`, the manager's `coverage_z_min_m`/`_max_m`, the
recorder's wall band) and makes the sim wall `hi + 0.3` m high (`shift_wall_scene.py`, argument 6; the stock wall is 2 m and the world
generator puts its bottom on the floor). `MULTI_STAND_SCENARIO` (`make_scenario_scene.py`, obstacles and named walls) is MuJoCo only and
stops the Gazebo script with exit 2. NOT verified in Gazebo (no run): the 2.3 m wall in the generated world, the tool reaching z 2.0 with the
lift near its top (the tool sits 6.5 cm short of the tcp, see above), the MoveIt octomap, which is only the patch plus a 5 cm rim here (MuJoCo
pushes the whole sim wall as `walls_sim.pcd` and a curtain), and the reach settings that go with a tall wall (MuJoCo needed `MULTI_STAND_MIN_CLEARANCE`
about 0.42 and `MULTI_STAND_REACH_FRACTION` 0.8). Command:
`MULTI_STAND_PATCH_Z=0.6,2.0 MULTI_STAND_DOCK_IK_CONTINUITY=true MULTI_STAND_REACH_FRACTION=0.8 MULTI_STAND_MIN_CLEARANCE=0.42 bash $(ros2 pkg prefix sim_gazebo)/lib/sim_gazebo/run_multi_stand_pass.sh`.

| run | columns | coverage | peak (score) | RMS error | in band | result |
|---|---|---|---|---|---|---|
| a | 9 of 9 (stand 0: 6, stand 1: 3) | 0.997 (2782/2790) | 922 N | 13.9 N | 0.82 | scorer passes |
| b | 4 of 9 (column 3 press `failed_runtime`, then 5 columns failed on stand 0) | 0.716 | 3119 N | 321 N | 0.57 | fails |
| c | 7 of 9 (stand 1 columns 0 and 1 failed) | 0.763 | 3424 N | 147 N | 0.67 | fails |

Pass rate 1 of 3. Both stands were reached every time (arrival error 4 mm, 0.014 rad). MuJoCo's twin: 9 of 9 once and 5 of 9 once
(`docs/sim_mujoco.md`). The force numbers are far worse than the MuJoCo ones (20 N peaks): the manager's own `peak_force_n`
(conditioned wrench) was 236 to 380 N in runs that finished all columns, the ground truth peaks are single-sample impacts.

**Re-measured with the arm meshes on and the tip bump stop** (this branch, idle host, 3 runs in a row, same script, reachability map reused):

| run | columns done | coverage | peak (score) | RMS error | in band | samples above 350 N / 1000 N | result |
|---|---|---|---|---|---|---|---|
| 1 | 6 of 9 (columns 0 to 2: dock failed) | 0.749 | 1368 N | 75.9 N | 0.53 | 1198 / 252 of 210k | fails |
| 2 | 8 of 9 (column 0: dock failed) | 0.939 | 1248 N | 34.3 N | 0.59 | 1058 / 12 of 246k | scorer passes (558 s) |
| 3 | 7 of 9 (column 2 only on retry, others failed) | 0.889 | 1758 N | 35.3 N | 0.62 | 627 / 4 of 249k | fails |

1 of 3 again. The bump stop did NOT bound the peaks: they are the same order as before (922 to 3424 N without meshes, 1248 to 1758 N
now). A fourth run with a softer, more damped stop (30 N/mm, 10 mm, 2000 Ns/m) completed 9 of 9 columns but regulated worse (in band
0.04, peak 1710 N), so the stiffer 50 N/mm / 5 mm stop is kept. Why the stop is not the cause: in the quasi-static overpress
(`contact_control_test.py`, tip 35 mm past the wall) the ground truth is 105.9 N with or without the stop, i.e. the tip never goes
rigid at the arm's servo stiffness; the spikes are sub-millisecond contact impacts (hundreds of samples above 350 N, but only a
few above 1000 N) at the start of a press or on a jam, which the constraint solver produces with whichever stop is behind the tip. A
force-limiting guard in the controller path (the `force_core` `ForceLimiter` is not wired into JTAC) would be the real bound; not
done here, the controller belongs to another change.

**Multi-stand with `wait_arm_settled.py`** (this branch, `fix/gazebo-multistand-dock`; 10 columns, two stands, same script and map, 3 runs in a row,
the host was NOT idle: the load average rose to 21 on 12 cores during run 1 to 2 from an unrelated browser, run 3 ran at 13 to 18; every run
started after the loadavg gate of below 12; the start/end loadavg was only sampled from run 2 on, so run 1 has none):

| run | columns done | coverage | peak (score) | RMS error | in band | result | load at end | `settle.log` waits |
|---|---|---|---|---|---|---|---|---|
| 1 | 6 of 10 (stand 0: columns 4, 5, 6 dock failed; stand 1: column 3 dock failed) | 0.601 | 35.8 N | 2.4 N | 0.85 | fails | not sampled | 2.7 s, 20.3 s, 505 s |
| 2 | 10 of 10 | 0.941 | 54.0 N | 3.7 N | 0.85 | scorer passes | 16.7 | 2.7 s, 430 s |
| 3 | 10 of 10 | 1.000 | 3025 N (one impact, RMS 88 N) | 88.0 N | 0.55 | scorer passes | 17.7 | 2.7 s, 47.1 s |

2 of 3 pass against 1 of 3 and 1 of 2 before, but with 3 runs on a loaded host that is not a demonstrated improvement. Peaks are 35 to 54 N in the two
runs without a single-sample impact (before: 1248 to 3424 N); run 3 has one 3025 N sample. The refused-plan pattern of run 1 is the old one: the
OMPL `*_approach` segment completes (29 s) and the next Cartesian dock plan is truncated at the self-collision pair `arm_forearm_link` <->
`arm_wrist_3_link` / `tool_mount_link` and refused 6 times, then `recovery jog refused: the good state is too far away`. That fits a joint
state that still lags the plan (gz position loop, 10 s time constant) at the start of the dock plan. `wait_arm_settled.py` only runs in front
of the stand arrival world-model reload (the stow move before a stand), so it does not cover the lag after an in-stand approach segment: in run 1 the
failing docks were the first ones of stand 0, 37 s after the arrival, and the settle wait before them had returned after 2.7 s (the arm was at rest). Whether
the load (timing) or the approach lag caused the failures could not be separated in 3 runs; not ruled out. Not tested: `dock_approach_extra_m`,
the dock standoff margin, the wall octomap (0.98) vs the Gazebo wall (0.915), a slower approach (`retime_vel_scale`); no collision check was loosened.
The next step is a settle wait between the approach and the dock (a manager hook) or a slower approach retiming, measured on an idle host.

**Re-measured again on this branch (27 s spray seed; the multi-stand pass has no seed move, so the fix does not touch it), 2 runs, same script,
reachability map reused, `ROS_DOMAIN_ID` 81, 82:**

| run | columns done | coverage | peak (score) | RMS error | in band | result |
|---|---|---|---|---|---|---|
| 1 | 8 of 10 (stand 1 columns 2 and 3: dock failed, 6 attempts each, plus a retry) | 0.746 | 2560 N | 63.8 N | 0.58 | fails (1095 s) |
| 2 | 9 of 10 (column 0: dock failed on stand 1) | 0.990 | 1476 N | 96.1 N | 0.62 | scorer passes (1149 s) |

1 of 2 (with the two earlier sets, 3 of 8 over the meshed physics). Both stands are reached every time (arrival error 4 mm and 20 mm).
The columns lost are always on stand 1 (the second stand, after the base drove): the dock plan is refused (`wall_column_N_dock`
`planning_failed`, 12 to 24 times per failed column), and the manager logs `CartesianPlanner: collision truncation` for
`<octomap>` against `tool_mount_link` (138 times in run 1) and `arm_upper_arm_link` against `lift_carriage_link` (22). That is the tool
mount, in front of the wrist, meeting the wall octomap plane (x = 0.98) at the dock standoff of 0.04 m with a 0.1 m approach, not the
wrist-over-the-wall mechanism of the spray seed. Not root-caused here (the pass was only re-measured); the likely levers are the
`dock_approach_extra_m` / `dock_standoff_m` margins and the stand's arm base y, not the collision checking. Peaks are the same single-sample
impacts as before.

Three things this exposed, all fixed here:
- **Ground truth under `base_motion`.** `contact_ground_truth.py` looked the tcp up against the TF frame `world`, which does not
  exist when the world joint is dropped, so the contact force was silently 0 and the first multi-stand run scored coverage 0 although
  all 9 columns were done. The launch file now passes `world_frame: odom` (odom starts at the spawn pose, the world origin).
- **Goal before the manager's TF listener is up** aborts with "no TF odom -> arm_base_link"; the script waits 10 s first. (The race
  is in the manager and is left to its owner.)
- The recorder takes `--frame odom` and the wall in odom, like the MuJoCo one.

Not done: the stand 1 dock failures with the meshes; a controller-side peak-force guard; `run_stand_pass.sh` (single stand, `stand_drive.py`) has no Gazebo twin; the scorer's thin 0.9 limit on peak force is not
used (`--max-peak` default 0), so a pass with a 922 N spike still passes; a cancel run (`MULTI_STAND_CANCEL_AFTER_S`) was not tried;
the spray with a different wall x, and a run with a wall that the tool tip really sits 0.30 m from, were not done.

## Running a pass with cuRobo as the planner

Run twice on 2026-11-21 in the multi-stand pass: **no usable result** (see below). It makes cuRobo v0.9.0 the free-space planner of the manager in a
Gazebo pass; contact seams stay on MoveIt Cartesian. The selection file is
`manipulation_manager/config/planning_curobo.yaml` (`free_space: curobo`, everything else as the default `planning.yaml`;
each choice is explained in the file: IK and collision stay MoveIt because the manager's planners do not call the selected
plugins and cuRobo's collision input is joint-space only, no `scene` plugin because the manager does not feed it).

Two containers, one host: the cuRobo node runs in `motion-planner:full` (GPU, `--network host`), the sim and the manager in
the image you already use for the pass (`docs/sim_gazebo.md` Run). They find each other through DDS, so both need the same `ROS_DOMAIN_ID`
(and the same RMW, and the same IPC namespace if Fast DDS shared memory is on: add `--ipc host` to both, or set
`CUROBO_DOCKER_ARGS=--ipc host`). The manager container needs `curobo_planner` and `curobo_bridge_msgs` built (they are
in the workspace; `motion_planner_ros` loads the `curobo` plugin from `curobo_planner_plugins`); the node container needs
`curobo_bridge` and `curobo_bridge_msgs` in an install space.

1. Generate the 7-joint robot config (lift + UR10e, joint order of the manager's `lift_arm` group; GPU, a few minutes):

   ```bash
   docker/tools/generate_curobo_7dof.sh --out "$PWD/build/robot_assets/ur10e_telescopic"
   # -> build/robot_assets/ur10e_telescopic/lift_arm.yml  (absolute paths inside: do not move the directory)
   ```

2. Start the node (waits for `cuRobo ready` and the six services, then returns; the container keeps running):

   ```bash
   export ROS_DOMAIN_ID=7          # any value, the same in the sim container
   docker/tools/run_curobo_node.sh start --ws "$PWD" \
       --robot "$PWD/build/robot_assets/ur10e_telescopic/lift_arm.yml" --max-boxes 256
   ```

   Add `--esdf-dims 2,2,2 --esdf-voxel 0.04 --esdf-center 0.9,0,1.2` to reserve an ESDF grid (not used by the pass).
   `docker/tools/run_curobo_node.sh status|logs|stop` manage it.

3. Start the pass with the env var, in the sim container with the same `ROS_DOMAIN_ID`. The path must be readable
   there (the installed share or the repo mount):

   ```bash
   export ROS_DOMAIN_ID=7
   MANAGER_PASS_PLANNING_CONFIG=$(ros2 pkg prefix manipulation_manager)/share/manipulation_manager/config/planning_curobo.yaml \
       src/simulation/sim_gazebo/scripts/run_manager_pass.sh
   ```

   `run_multi_stand_pass.sh and run_spray_pass.sh` takes the same variable. The variable adds `planning_config: <path>` to the `manager.yaml` the script writes
   into its output directory (the launch's `params_file`), so with the variable unset nothing changes.

4. `docker/tools/run_curobo_node.sh stop` afterwards.

`gz_pass_common.sh` is unchanged: it does not write the manager parameters, each pass script does.

### What the first Gazebo runs showed (2026-11-21)

The multi-stand script now also pushes the wall to the node at every stand arrival (`MANAGER_PASS_CUROBO_WORLD=1`, `source_frame:=odom`) and sets
`seed_start_from_live_state` and the dock seed, as the MuJoCo script does. Three findings, none a pass:
- With the sim container on the default user (root in this image) and the node on uid 1000, every cuRobo call timed out; a second try with the sim as
  uid 1000 left the manager without a goal. Forcing UDP transport for both (`FASTDDS_BUILTIN_TRANSPORTS=UDPv4` in both containers) fixed discovery:
  the wall loaded in under a second.
- With cuRobo, the first approach "completed" through cuRobo but the tool stayed at the stow pose; the OMPL retry ended 0.83 m short of the approach pose.
- **The same pass without cuRobo fails too** (control run, default planning config, 0 of 10 columns, coverage 0): `move_group` reports
  `Invalid goal state` for the dock goal and `Start state out of bounds`, and 140 approach plans fail. Adding the MuJoCo dock seed did not change it
  (0 done, 6 failed within the first stand). So the Gazebo multi-stand pass is broken independently of cuRobo; the earlier runs recorded below completed
  at least the first stand. Not isolated (suspects: the whole-wall octomap and approach-pose check merged for MuJoCo, the lift joint a hair below its
  limit in the start state).

### Gazebo two-stand pass: findings and fixes of 2026-11-21

Same-session runs of `run_multi_stand_pass.sh` (two stands, ten columns, no cuRobo), one run each, host load 1 to 3:

| code | columns done / failed | score |
|---|---|---|
| commit before the second-stand fix (#110) | 9 / 1 | peak force 583.9 N in the feedback; the pass itself ended `SUCCEEDED` with 1 failed column |
| main with the seeded dock IK (no Gazebo changes) | 0 / 10 | coverage 0.0 |
| main, seeded dock IK off for Gazebo (`dock_ik_seeded: false`) | 4 / 6 | coverage 0.42, peak 39.7 N |
| main, seeded dock IK off and the live start state clamped into the joint bounds (this change) | 6 / 4 | coverage 0.66, peak force 68.6 N in the feedback, 1820 N in the scored contact trace |
| main after #157 (the Cartesian planner start state clamped too), same script | 1 / 9 | coverage 0.16, peak 41.6 N in the feedback, 1240 N in the scored trace; stand 1 not reached (the arm could not stow) |

- **Cause of the regression:** the seeded dock IK (a joint goal on the previous dock's branch, added for the second-stand fix in MuJoCo) gives a configuration
  MoveIt calls an invalid goal in Gazebo, and the arm ends in poses from which later plans fail; with it off the Gazebo script uses the planner's pose goal
  as before. MuJoCo keeps it on (`dock_ik_seeded` defaults to true; `MULTI_STAND_DOCK_IK_SEEDED=true` turns it back on in the Gazebo script).
- **Second cause:** `Joint 'lift_joint' from the starting state is outside bounds by -2e-14` (a rounding error, 0.00000000000002 m below the lift's lower limit): MoveIt's
  `CheckStartStateBounds` rejects such a start state and every plan then fails in milliseconds. `OmplPlanner` already clamped an explicit start state; it now also
  clamps the live state it takes when none is given.
- **Still failing:** 4 columns (the two stand-1 columns' approach and the stow among them), 19 start-out-of-bounds errors remain in the run with magnitudes of 1e-16 to
  2e-14 even with the clamp, so some request path still sends an unclamped start state (not found; the only caller of `MoveGroupInterface::plan` is `OmplPlanner`);
  force peaks of 1820 N in the scored trace (583.9 N before the second-stand fix) are an unrelated problem of the Gazebo contact model that this pass shows and
  does not explain. The Gazebo two-stand pass is therefore still failing; the numbers above are single runs.

- **Cause found (2026-11-26): the joint loop gain, not the planner, the tool or the contact model.** A baseline run on main (no options, headless, idle host)
  gave 3 of 10 columns, coverage 0.32 (884 of 2790 cells), peak 1886 N, wall gap 57 mm, 1592 s. Its `manager.log`: 77 `approach attempt ... ended 0.13 to 0.91 m from the
  approach pose` with `tool still moving after 4.0 s of settling` each time, 5 `dock failed`, and three columns that docked to 2 to 4 mm but
  `17 to 85 deg off the standoff pose`, so no press. gz_ros2_control's position loop (`jtac_position_only`) has a gain of 0.1 /s, a 10 s time constant,
  while a planned approach lasts 1 to 6 s: the joints are still converging when the manager looks, 4 s later. The 4 s settle check only watches the
  tool position, which does not move when wrist 3 (the tool axis) turns, so it passes while the roll is tens of degrees off. Every failed column starts from that
  half-converged arm (wrist joint winding to -4.4 rad in the log), which is what the earlier IK-branch notes above saw. The force peaks are the tool
  meeting the wall in these off-pose arms. MuJoCo's position actuators are far stiffer (kp 10 N m/rad per N m of effort limit, `mjcf_generator.py`) and follow the plans.
  **Fix:** launch argument `position_gain:=G` (xacro `gz_extra_params`, a second `<parameters>` file with `gz_ros_control.position_proportional_gain`),
  and `run_multi_stand_pass.sh` now defaults `GZ_POSITION_GAIN` to 2.0 (the plugin default stays 0.1 everywhere else; `GZ_POSITION_GAIN=0.1` gives the old behaviour).
  Same script, same map, headless, one run each unless noted (peak = scorer's ground truth; the feedback peak is the manager's conditioned wrench):

  | gain /s | columns done | coverage | peak (score) | wall gap max | duration | scorer |
  |---|---|---|---|---|---|---|
  | 0.1 (main) | 3 of 10 | 0.32 | 1886 N | 57 mm | 1592 s | fails |
  | 1 | 6 of 10 (10 `not pressing`, orientation) | 0.70 | 29.6 N | 22 mm | 421 s | fails |
  | 2 (4 runs, the last one on the new script default) | 10 of 10 each | 1.00 each | 58.7, 50.9, 44.6, 53.5 N | 15, 12, 7, 13 mm | 540 to 559 s | passes 4 of 4 |
  | 3 | 7 of 10 | 0.90 | 15 005 N | 56 mm | 534 s | fails |
  | 4 | 8 of 10 | 0.96 | 17 036 N | 58 mm | 583 s | passes (coverage only; in-band 0.05) |

  The usable window is narrow: at 3 /s and up the stiff joints bounce on the wall (the earlier 8 kN note under `jtac_position_only`), at 1 /s the
  roll is still off at the dock. 2 /s is a measured sweet spot, not a derived one. At 2 /s the peak is 45 to 59 N against about 20 N in MuJoCo and the
  in-band fraction is 0.45 to 0.53, so the force quality is still behind MuJoCo (why is not isolated; the soft tip and the 200 Hz controller are
  suspects, not tuned here). The single-stand `run_manager_pass.sh` (4 columns, 930 cells) shows the same thing: at 0.1 /s on main, run 1 docked
  nothing useful (coverage 0, peak 1131 N, 4 columns `not pressing` or `dock failed`), run 2 got coverage 1.0 with a 1100 N peak; at 2 /s 4 of 4 runs
  have coverage 1.0, peaks 31 to 59 N, RMS error about 3 N, but only 24 to 34 % of the contact samples in the force band (the older 0.85 was at 0.1 /s). It
  defaults to 2.0 now too (`GZ_POSITION_GAIN`). Not verified: other profiles, the spray pass (it keeps the plugin default, its 27 s seed move was
  built for the slow loop), a tall wall, a loaded host beyond the load average of 19 seen during 2 of the gain-2 runs. A better fix would be a settle check that
  includes the joints, or a properly tuned joint model; neither is done.

- **Run after #157 (2026-11-21):** no `Start state out of bounds` error at all (0 of the 19 earlier ones), so the unclamped path was the Cartesian planner. The pass is still
  failing and was worse in this single run (1 / 9; the earlier run was 6 / 4, so the pass varies a lot between runs). What the log shows: the first dock approach on stand 0
  ends in one IK branch (`q2 = -0.62`), the next attempt jumps to another (`q2 = +2.49`, shoulder folded back) and every column after it fails `dock failed` from that
  pose, with the wrist joint winding down to -4.6 rad on the one column that docks (column 9); the stow then fails 36 times (`OMPL plan failed`). That is the IK-branch and
  wrist-winding problem of `docs/development_plan.md` section 4 (`ColumnIkChain` is the first piece; it is not yet in the manager). Not caused by cuRobo (this is the MoveIt pass).

- **Opt-in dock continuity (`dock_ik_continuity`, default off; not built or run):** `manipulation_manager` can choose the dock joint goal among IK solutions from the previous dock, the live
  state and `dock_seed_joint_state` (`core/dock_ik_selector.hpp`, ROS-free): the closest to the previous dock wins (max |dq|, non-lift joints wrapped), a flip of the sign of a
  `dock_ik_branch_joints` joint (default `[1, 3]`, the shoulder pan and the elbow: in the Gazebo log the pan went -0.62 to +2.49 and the elbow +0.87 to -0.94) or a `dock_ik_wrist_joint` (default 6) outside `[dock_ik_wrist_min_rad, dock_ik_wrist_max_rad]` (default +-3.2) is dropped; none left means
  the old seeded IK. Turn it on with `MULTI_STAND_DOCK_IK_CONTINUITY=true` in this script (it works with `dock_ik_seeded: false`). The default joint indices are a guess for the
  lift-first UR10e group, check them against the `q2` of the log before relying on it. Gtested with a fake IK only; whether it fixes the pass is not measured.
- **Opt-in recovery on the same branch (`recovery_keeps_branch`, default off; not built or run):** the rerun showed `approach_short`, then a jump to another branch. `recoverArm` jogged toward `last_good_state_` of any branch and the next attempt used a planner-sampled pose goal. With the flag the jog goes only toward a configuration on the live branch (last good, else the last docked one, else the arm stays) and the attempts after a short approach keep a joint goal from `selectDockIk` with the live state as reference (`core/recovery_branch.hpp`, 6 gtests with fake IK, host g++). Uses the `dock_ik_*` branch and wrist limits. Whether it fixes the 9 failed columns is not measured.

### Log lines that show it

- Node container (`run_curobo_node.sh logs`): `cuRobo ready: 7 joints, tool ['tcp_link']`. If instead
  `cuRobo planner unavailable: ...` appears, the services answer `unavailable`.
- `manager.log` at start-up: `planning backends from <path>/planning_curobo.yaml: cartesian=moveit_cartesian free_space=curobo ik=moveit_ik collision=moveit_collision`
  (`manipulation_manager_node.cpp`, `buildPlanners`). A bad selection stops the node with
  `planning backend '<plugin>' (<role>) failed: [<code>] <message> (config <path>)`.
- Per segment: `segment_exec id=.. label=.. outcome=.. mode=.. planner=.. ...` (`MotionExecReporter`). **`planner=` is not
  proof of cuRobo**: `MotionPlanner` fills it with the legacy planner name (`ompl`) whatever plugin did the work
  (`motion_planner.cpp`, `planner_used = planner_for_segment`), so a cuRobo transition reads `planner=ompl` too.
  The same line now carries `fsp_backend=<name>` (`Planner::name()` of the free-space plugin that produced part of the segment: `curobo`, `moveit`, or `-` for a pure Cartesian segment); that field is the direct evidence. Authored and unit-tested, not yet seen in a sim run.
- Evidence that cuRobo planned: `nvidia-smi` shows the node's process and its utilisation rises during transitions; the
  trajectory of a transition should look like cuRobo's (dense, 0.025 s interpolation; not checked); and the negative control: stop the node
  (`run_curobo_node.sh stop`) and re-run: transitions the Cartesian attempt cannot do fail with
  `cuRobo planner service is not available` (`failure_reason_code: unavailable`, within `wait_for_service_sec` = 5 s each).
  The node logs nothing per call, so there is no call counter; if one is wanted, a log line in `ros_node.py` is a one-line change.

### Checklist for the run

- [ ] `cuRobo ready` in the node log; six services under `/curobo_planner` (`ros2 service list`) seen from the sim container.
- [ ] Manager start-up line names `free_space=curobo`; no `[unavailable]`/`[unknown_plugin]` error.
- [ ] Contact segments (`press`, `stroke`, `retract` labels) are `mode=cartesian`, completion as in the plain-MoveIt run.
- [ ] Transition segments (`mode=fsp`) succeed; compare time and path against the MoveIt run (same seed and scene).
- [ ] How often cuRobo was actually reached: transitions are tried as Cartesian first, so only those the Cartesian attempt
      falls short on (and jump or collision bridges inside contact segments) go to cuRobo. Expect few; if none, the
      pass proves nothing about cuRobo. The negative control above shows which ones.
- [ ] With the node stopped: those segments fail as `unavailable`, the manager does not hang (each call waits at most 5 s).
- [ ] Score of the pass unchanged (coverage, force) against the MoveIt-only run.
- [ ] Joint order: a plan from cuRobo has 7 positions in `lift_joint, arm_shoulder_pan_joint .. arm_wrist_3_joint` order.

### Risks found by reading the code

- **cuRobo plans in an empty world.** The scene plugin is not selected and the manager does not feed the `ScenePlugin`
  (`docs/backend_selection.md`, Limitations); nothing calls `setWorld` / `updateWorldGeometry` of the client. The wall in
  MoveIt's octomap and any later scene update are invisible to cuRobo, which also checks only against its own robot
  spheres (self-collision). A cuRobo transition can therefore pass through the wall. Keep transitions short and in free air,
  or feed the world by hand (`ros2 service call /curobo_planner/set_world ...`) before the run. Syncing it with the manager's
  scene updates needs a manager change (another PR) and is not authored here.
- **Frame.** The node works in the robot base frame of the generated URDF (`base_link`, `lift_arm` chain); pose goals are
  sent as given by the manager, whose `frame_id` is `base_footprint`. The client only checks a world update's frame when
  `Options::base_frame` is set (it is not set from the YAML), and rejects a differing frame (test `RejectsAWorldInAnotherFrame`).
  Whether `base_footprint` and `base_link` coincide for this profile was not checked; joint goals are not affected, pose goals are.
- **One planner per process.** One cuRobo node, one planner; the manager's plugin shares one client. Do not start a second
  node or run the GPU tests/benchmarks at the same time on a 4 GB card.
- **First-call compile.** CUDA/Warp kernels compile in the node's start-up warm-up (about 40 to 60 s cold, shorter with the
  `~/.cache/motion-planner-curobo` cache), before the services exist; `run_curobo_node.sh` waits for it. A plan call is not
  expected to pay it, but a first plan with new shapes may be slower than later ones; `timeout_sec` is 60 s against the
  manager's own segment timeouts (not checked against them).
- **Cartesian-first.** `free_space` keeps "Cartesian first, free-space planner on shortfall", and `curobo` also serves as the
  bridge inside contact segments; "contact seams stay on Cartesian" holds for the seam itself, not for a bridge around a jump.
- **Plan-only pose goals.** cuRobo takes a joint goal or exactly one pose goal and no Cartesian path; the lift is in its
  joint set (limits 0 to 1.5 m, lift velocity from the profile is not in the config: time scaling not checked).
- **Same network, two containers.** Mismatched `ROS_DOMAIN_ID`, RMW or SHM settings show up as `service is not available`.
- Not verified: everything above was read from source; nothing was built or run.

## Room pass (`scripts/run_room_pass.sh`: the four walls and the ceiling)

Status: written, NOT run in a simulator (the ROS nodes were not even compiled on the host); the ROS-free parts are host tested. The
project goal is full coverage and no collisions in an enclosed room, first in Gazebo. `ROOM_PASS_CEILING=1` (default) works the four walls and
the ceiling (stage 2: tool pointing up, horizontal stands, the lift cut below the ceiling, the ceiling slab in the world and the scene);
`ROOM_PASS_CEILING=0` is the four-wall pass of stage 1 (world without the slab).

```bash
ROOM_PASS_REPO=$PWD ROOM_PASS_OUT=/tmp/room_pass GZ_POSITION_GAIN=2.0 \
  ROS_DOMAIN_ID=191 \
  src/simulation/sim_gazebo/scripts/run_room_pass.sh        # or ros2 run sim_gazebo run_room_pass.sh
```

`ROOM_PASS_REPO` is the source checkout (the room generators read `sim_gazebo/wall_world.py` from it). The default height band is 0.6 m to
(room height - 0.4 m): with the default arm (1.3 m reach, shoulder 1.17 m on a 1.5 m lift) `room_plan_tool` finds no stand for the full
0 to 2.6 m wall (checked offline: every wall reported not planned), so a full-height request stops the pass; `ROOM_PASS_Z_BAND` changes the band, and the
coverage figures of the plan are relative to it (the verify result also gives them as a share of the whole faces). The header of the script lists every knob; the arm, dock and speed knobs are those of `run_multi_stand_pass.sh`
(`MULTI_STAND_*`). The flow:

1. (Ceiling: the closed `room.sdf` is the world, `room_plan_tool --include-ceiling --ceiling-gap 0.5` plans it, `stand-scenes --ceiling` puts the slab in every stand's scene, the manager's `dock_ik_lift_max_m` follows the cut lift, and the slab is a collision face for the scorer: any arm, lift or tool contact with `room_ceiling` outside a ceiling contact stage counts.) `scenario_sync.room_gz gen` writes the room (default 4 x 3 x 2.6 m, centred on the origin: `docs/scenario_sync.md`): `room_walls.sdf`
   (closed, door-free, no ceiling slab; the arm and the lift may pass the ceiling plane, the manager does not know about it yet), the
   planner's scene with every plane `pad` = 6.5 cm behind the physical face (the same offset as the single wall: face x 0.915, plane x 0.98),
   and checks that the spawn (world origin) is 0.6 m inside.
2. `room_plan_tool` (`docs/coverage_planner.md`, "Room plan file") plans the four walls from the origin: 8 stands on the default room, corner
   stands serve two walls. A plan that does not cover every face stops the pass (`ROOM_PASS_ALLOW_PARTIAL=1` runs it anyway).
3. `room_gz stand-scenes` writes one MoveIt scene cloud per stand (the whole room 3 cm in front of every face, the stand's own contact patches at
   the tcp plane).
4. `sim.launch.py world:=room_walls.sdf` spawns the robot at the origin (odom = world); `stand_navigator`; no reachability node or map (the
   stands come from the plan, `base_check` is off).
5. The manager runs in room mode (`room_plan_path`, `docs/manager_parameters.md`): per stand stow, `navigate_to_stand`, load that stand's scene
   (`stand_arrival_command` with `{stand_id}`), run the columns of its face(s) with each column's own wall direction, a retry pass if enabled.
6. `record_run.py --frame odom` records the tool point; `room_verify.py` scores coverage per face from it (tool within `ROOM_PASS_BAND` = 2 cm
   of the face plane with at least 1 N, footprint half a swath) and merges `room_measured` and `room_coverage_passed` into
   `verify_result.json`, next to the manager's own `room` block (derived from column outcomes). `collision_score.py` (when
   installed) adds the `collisions` block; segment labels `room_<face>_column_<n>` name the target face. The pass fails when any face is below
   `ROOM_PASS_MIN_COVERAGE` (0.95) or there is a collision over `ROOM_PASS_MAX_COLLISIONS` (0); the scorer's `verified` flag (it needs manager.log stage windows and the recorder's `run.csv.start.json`) decides exit 3, which fails the pass. `link_contacts_self_collide:=true` must not be passed: it crashes gz sim (the lift stages overlap by design, an ODE aabb assertion), so the script refuses it and arm self-contacts stay unmeasured in Gazebo. The single-wall `score_run` is not run (it scores one plane).

First Gazebo run (`gazebo-room1`, band 0.4 to 2.2, ceiling on, stopped by hand): 1 contact segment completed in the whole run. Of the north wall's
attempts 23 approaches worked and 230 failed, with 17 dock and 14 retract failures; the ceiling had 45 approaches ok, 222 failed, 34 dock failures; no
segment on east, west or south (stand 1 onward: "could not stow the arm for the drive", every stand "not reached"). `manager.log` shows 969 `collision
truncation` lines `<octomap> <-> base_link`, 495 with `tool_mount_link`, 1888 `planning_failed`, and `prime_continuity` failing in 4 to 6 ms at the very
first stand. Cause found by reading the log against the profile: the planner's footprint was a 0.35 m disc, the generic base is a 0.9 x 0.6 m box
(`generic_base.xacro`, corner circle 0.54 m), so the stand at 0.45 m from the face put the base's front edge on the wall face, 3 cm behind the planning-scene
plane (face - 0.03): the start state itself was in collision with the octomap, so every free-space plan from the stand failed at once (4 to 6 ms) or
timed out (about 5.3 s each, hundreds of times), and the later stows failed the same way. The default footprint is now 0.55 m (`ROOM_PASS_FOOTPRINT`); a host
test keeps every corner of the box inside the scene planes at every stand and fails with 0.35. The 216 columns in the log are the plan's own column
count (4 walls and the ceiling at a 0.14 m swath), not a retry loop; the 99.68 % in `room_plan.log` was 181 of 56653 cells on the east wall, a 1.8 m column of the raster, i.e. one 1 cm cell wide (inferred from the counts, the cells were not dumped), at the
0.35 m footprint's stand windows, with 0.55 m the same plan reports 100 % on all five faces and is complete (offline, `room_plan_tool`); a lower bar is now
an explicit `ROOM_PASS_REQUIRED_PERCENT`. Not shown by the log and not fixed: why the stow failed from the end pose of stand 0 (the arm may have been left
in collision with the scene by the failed columns; the wall-out recovery ran without effect), whether the arm's own reach and the `arm_upper_arm_link
<-> lift_carriage_link` collisions (288 lines) disappear at a clear stand. With the footprint fixed these are the next suspects, not a conclusion.

Second Gazebo run (`gazebo-room2`, 0.55 m footprint, band 0.4 to 2.2, stopped after 7 minutes): north wall, stand 0 only. Column 0: approach, dock and press
completed; the contact stroke stopped at 32 of 36 waypoints (the stroke runs from z 2.14 down, so it stopped near z 0.5, 0.1 m above the band's lowest row)
with `collision truncation` `<octomap> <-> tool_mount_link` and `arm_upper_arm_link <-> lift_carriage_link`, and "no jump-safe collision-free configuration";
column 1 dock failed; columns 2 to 4 approach failed (98 of the log's 120 truncations are `<octomap> <-> tool_mount_link`, 11 are the upper arm against the lift carriage,
6 forearm against the octomap), column 3's approach started at z 0.399. What this run supports and what it does not:
- Real and fixed: the scene patch around a stand's strokes had a 5 cm rim, the tool mount is a cylinder of 4 cm radius whose front end sits on the physical face at
  contact (generic_tool.xacro: length 0.1 m, tcp 0.165 m, pad 1 cm), so at the stroke ends the mount was 1 cm from the scene plane that lies 3 cm in front of the
  face: truncation there. The rim is now 0.10 m (`--rim`, `PATCH_RIM_M`).
- Probably real, not fixed by a parameter: the upper arm against the lift carriage at the lowest rows (lift near 0, arm folded down). That is a reach limit
  of this arm on this lift at the stand distance (0.85 m from the north wall to the arm base), not a planning-scene error; the parametric reach model of the
  planner says the sphere around the shoulder reaches z 0.4, the real posture with the tool square to the wall does not. The default band now starts at 0.6 m
  (`docs/reachability.md` reports 0.6 to 2.0 m reachable at 0.85 of the reach for a wall 0.72 m away). That is a choice from those documents and the log, not a
  measurement of this arm: whether 0.6 m works is what the next run shows. Rows below the band are not covered and are reported as such: the plan file
  carries each face's `full_area_m2`, the manager's `room` block has `coverage_of_full_face_percent` and `coverage_total_of_full_faces_percent`, and
  `room_verify.py` the same from the recording, so a pass with the band cut shows well below 100 % of the whole walls.
- Not explained: why `prime_continuity` and the stow alternate between failed and completed after a failed stroke (the arm is left near the scene after the
  truncation; each failure is a start state in collision or a planning timeout, not separated in the log).

Third Gazebo run (`gazebo-room3`, band 0.6 to 2.2, 12 stands, stopped by hand): approaches mostly worked now, no stroke completed. North stand 0, each column
is one 1.6 m stroke of 32 waypoints (0.052 m apart): column 0 (rising from z 0.60) 25 of 32 and stopped at tcp z 1.84, column 1 (descending from 2.15) 10 of 32
and stopped at z 1.66, column 2 (rising) 25 of 32, z 1.80. Joint states at those stops, run through the profile's kinematics (the URDF of an earlier run, base at the
stand): column 0 lift 1.06 m, arm base z 2.23, shoulder link origin 2.41, forearm origin 2.28; column 2 lift 0.97, forearm origin z 2.48 (elbow up); the scene's
ceiling plane is z 2.57. The truncations match: `<octomap> <-> arm_shoulder_link`, `arm_upper_arm_link`, `arm_forearm_link` in columns 0 and 2 (the arm against the
ceiling plane; the scene patch around the stroke is clear of the wall, checked in the cloud: patch x -0.55..0.55, z 0.5..2.3 at the tcp plane), and in column
1 `arm_upper_arm_link <-> lift_carriage_link` at lift 0 with the elbow down (forearm origin z 0.98, below the shoulder at 1.35; joint 2 at -5.96 rad, another IK branch than
column 0). So at least two causes, neither a wall-scene problem: (1) the lift runs up to 1.06 m along a long stroke although the dock was limited to 0.995 m
(`dock_ik_lift_max_m` only limits the dock choice; the Cartesian stroke moves the lift freely), and with elbow-up the arm base plus shoulder and elbow reach the ceiling
plane; (2) every column picked another IK branch: `dock_ik_continuity` was false in the room script, true in `gazebo-ng-film1_out`, whose
strokes are 0.3 m long (z 1.0 to 1.3) against 1.6 m here. The `<octomap> <-> tool_mount_link` truncation in the same lines is not explained by the geometry (the mount's front end
is on the face, inside the patch cut-out); it may be a neighbouring voxel of the patch edge or the stroke's next waypoint. Changes: strokes are cut into pieces of at most
0.4 m (manager `room_max_stroke_m`, `ROOM_PASS_MAX_STROKE`; each piece docks again, so the IK branch and the lift are chosen per piece, the pieces share their boundary
pose so nothing is left out), `dock_ik_continuity` defaults to true in the room script, and `ROOM_PASS_CEILING_GAP` is 0.7 (arm base 0.7 m under the ceiling plane,
lift cap 0.795 m); the plan is still complete (12 stands, 7 on the ceiling). All three are inferences from the log and the kinematics, not tested in the simulator; the lift can
still rise past the cap during a piece (nothing bounds it there), and one failed piece stalls its stand as before.

Fourth Gazebo run (`gazebo-room4`, 0.4 m pieces, dock continuity on, gap 0.7): 3.7 % of the band (2.6 % of the whole faces): north 20.3 % of its band cells,
east, west, south and ceiling 0. Counts from the manager log: contact 23 completed and 16 partial, approach 19 completed and 117 failed, retract 16 completed, 13
failed and 9 partial, prime_continuity 17 completed and 14 failed, stow 264 failed, final "23 done, 0 partial, 841 failed". What happened: stand 0 ran columns 0 to 28
(pieces) with the lift rising by about the piece length at every rising piece (dock at lift 0.75 to 0.83, end of the piece at 1.10 to 1.16); at column 29 the
retract ended with `arm_upper_arm_link <-> lift_carriage_link` in collision at lift 1.155 (arm base z 2.33), after which every start state was refused: columns 29
to 35 failed in about 5 ms per attempt (the truncation list at the live state is `<octomap> <-> arm_shoulder_link`, `arm_upper_arm_link`, `tool_mount_link`,
and the self pair), the stow after stand 0 failed with the wall removed from the scene as well (so what refuses the start state is the self collision, which the
wall-out retry cannot remove), the recovery jog was refused ("the good state is too far away for a jog": wrist 3 was at 4.71 rad against 0.0 in the stow pose, the
limit is 2.5 rad, the other joints are at most 2.2 rad away) and stands 1 to 11 were "not reached (could not stow the arm for the drive)". Changes: the
recovery jog limit is 5.0 rad and its speed 0.3 in the room pass (`ROOM_PASS_JOG_MAX_RAD`, `ROOM_PASS_JOG_SPEED`; the straight joint-space line from that state to the stow pose
is not collision checked, whether it is free is the next run's question); the dock may use only the lift stroke that is left after one piece (cap minus the piece
length, 0.795 - 0.4 = 0.395 m in the default room), so the end of a rising piece stays under the cap; and after 4 failed columns in a row a stand is given up
(`stand_abort_after_failed_columns`, `ROOM_PASS_STAND_ABORT`), its remaining columns counted failed and skipped, instead of 5 ms retries column after column.
What is not known: whether a dock at a lift of 0.395 m can reach the top rows (a dock failure would then be reported per column, not hidden), and whether the jog
gets the arm out of that pose without a collision of its own.

Fifth Gazebo run (`gazebo-room5`, #354, 12 stands, stopped by the client's fixed 6800 s at stand 7): east 36.7 %, north 21.6 %, west 0 %, south 0 %, ceiling 12.6 % of
their band cells (13.5 % of the band, 9.5 % of the whole faces). Stand timeline (wall clock): stand 0 north 1542 s, 1 east corner 639 s, 2 east corner 3362 s, 3 south
270 s, 4 west corner 54 s, 5 north corner 35 s, 6 ceiling 788 s, 7 ceiling cut off; no stand "not reached". Question 1, why stands 1, 3, 4, 5 got nothing: yes, the stand abort
fired at every stand from 1 to 6 ("4 columns in a row failed, giving up its remaining 116 / 74 / 32 / 116 / 142 / 8"), and what failed was the approach planning from the arrival
state, in about 5 ms, 96 times per stand (24 attempts for each of the first four columns), then the dock; the live state at arrival collides with the scene (the truncation
list is the same for the whole stand): stands 1 and 3 `<octomap> <-> tool_mount_link` (and wrist 2 and 3 at stand 3) with the tool at z 2.685 (the arrival ARMSTATE has
the elbow at -1.59 instead of +1.40 to +1.55: a mirrored stow pose with the tool above the scene's ceiling plane at 2.57 and inside the sim slab 2.6 to 2.7; stand 2 arrived the same
way, 2.685, and still got 46 approaches through), stands 4 and 5 (diagonal corner stands) `<octomap> <-> arm_wrist_2_link` and `wrist_3` with the stowed tcp at
(-1.702, -1.452) 1.8 cm from the south scene plane y = -1.47 and at (-1.954, 1.203) 1.6 cm from the west one x = -1.97. Every stand's first stow failed 6 times, was jogged,
failed again and only completed with the wall removed from the scene (stow 12 failed / 1 completed per stand), so the arm reached the stand in whatever state that last
plan ended in, not checked against the travel pose. Question 2, stand 2 (3362 s): contact 1540 s (35 completed and 15 partial pieces), approach 855 s (46 completed, 91 failed;
the completed ones include long free-space moves from the mirrored pose, mean 17 s), retract 230 s, dock 154 s (15 completed, 30 failed at 4.7 s), 12 failed stows. Changes
here: every stand faces its wall by default (`ROOM_PASS_CORNERS=0`: 13 stands instead of 12, still 100 % planned, no diagonal stand whose stowed arm reaches into the corner);
the arm is checked against the travel pose before a stand's columns (`travel_pose_tolerance_rad`, `ROOM_PASS_TRAVEL_TOL` 0.3 rad on every joint) and jogged there if not, which would
have caught the mirrored elbow (inferred: I did not find why the stow ended there); the client, recorder and joint log timeouts follow `ROOM_PASS_TIMEOUT`
(the recorder was fixed at 7200 s as well, so run 5's `run.csv` would have stopped there too).

Time budget (`room_plan.json` of that run: 341 m of strokes in 864 pieces of at most 0.4 m; segment times are the manager's `planning_ms + execution_ms`, wall clock as logged, I did
not check how they relate to sim time at your real-time factor): a completed contact piece takes a median 20.9 s (mean 28.9 s; 0.4 m at 0.02 m/s is 20 s); around it, per
completed piece, approach 1267 s over 74 completed approaches (median 1.7 s, mean 17.1 s: the free-space ones are long), press 3.0 s, dock 0.9 s, connector 2.7 s, retract mean 7.6 s
(median 0.8 s), prime 0.4 s: about 17 s of non-stroke time per piece against 21 s to 29 s of stroke, and 485 s were spent in failed segments, 319 s in stows, 1465 s of the 6824 s
log span in no segment at all (12 arrivals: navigation, the 487 000-point scene load, the settle wait). Projection for a full room if every piece worked: stroke 17 029 s at 0.02 m/s
(11 353 s at 0.03, 8 514 s at 0.04) plus 864 x 17 s = 14 700 s overhead plus about 1 500 s of arrivals, so about 33 000 s (9 h) at 0.02 and about 24 000 s (6.7 h) at 0.04. Levers, with
their cost: `MULTI_STAND_SPEED` is the largest (halving the stroke time at 0.04) but contact force quality above 0.02 m/s was never measured here; pieces of 0.6 m instead of 0.4 cut the
pieces from 864 to about 580 and the overhead by a third, but the lift drift that motivated 0.4 m (the lift rises by about the piece length) comes back; a coarser scene
(`ROOM_PASS_SCENE_STEP=0.02`, octomap 0.02) shortens each arrival, untested. The default `ROOM_PASS_TIMEOUT` is now 36 000 s.

Unverified, in the order the first run will probably show them:

- Ceiling: the tool pointing up with the lift raised, the dock IK and approach/retract along z, the stow from a raised-arm pose, and the arm's clearance to the slab are all unrun. The planner assumes the arm base 0.7 m below the ceiling plane (`ROOM_PASS_CEILING_GAP`); the manager does not itself keep the shoulder or the folded arm under the slab, only the scorer measures it. The ceiling stands are parametric (no RM4D map). A ceiling stand's base yaw is 0.

- The stand poses are arm-base poses from a parametric reach model (a sphere around the shoulder, the lift moving it), never checked against the
  RM4D map or MoveIt IK; the lowest and highest strokes (near the floor, near the top of a 2.6 m wall) and the corner stands (the base at 45 degrees
  to both walls, `yaw` 0.79 and the like) are the likely failures.
- `wall_dir_` is switched per column; code paths not touched (the wall dock standoff, the approach pose, the retract, `plan_stands` in a re-stand
  retry) were read, not run, with a wall that is not at +x. The tool frame yaw (-90 degrees) was chosen for the +x wall of the single-wall pass and is
  used for all four walls; whether the UR10e ready posture suits the other three is not known (`--tool-yaw` / `MULTI_STAND_TOOL_YAW`).
- Scene: 366 000 points per stand at 1 cm into a 1 cm octomap on every arrival; the load time and MoveIt's memory use are not measured. A tool inside
  the stand's patch box at the tcp plane is the old single-wall situation; at a corner the patches of two walls meet and the cloud of one face
  covers the other's edge.
- Stand navigation: the base drives between stands inside a room 4 x 3 m with only the stand_navigator's own obstacle handling; there is no costmap of
  the walls and no check of the base path (the planner checks stand positions only).
- The recorded run uses the ground-truth wrench along the tool: a stroke where the tool is lifted counts no coverage; a corner column pressed with
  the tool partly on the other wall counts on the plane within 2 cm only.

## Contact-force discrepancy (Gazebo 1240 to 1820 N scored, 40 to 70 N feedback, MuJoCo 22 N): hypotheses, not a diagnosis

Found by reading the code and config only. Nothing was built or run for this section (no colcon, no Docker, no Gazebo): the cause is **not found**;
the ranked list says what each suspect rests on and which run would confirm or kill it. Two traces are compared and they are not the same signal:

| | feedback peak (`peak_force_n`) | scored trace (`run.csv` -> `score_run`) |
|---|---|---|
| source | `/ft_conditioner/wrench_conditioned` (the gz `force_torque` sensor on the flange joint, payload removed), `|F|` of all three axes | `/ft_sensor/ground_truth_wrench`: the gz `contact` sensor on `tool_tip_link_collision`, `|Fz|` along the tool |
| window | only while `tracking_peak_` is set: the press and stroke segments of a column (`manipulation_manager_node.cpp`, `tracking_peak_ = true` before `_contact`, false after) | the whole run: dock, approach, retract, stow, and every stand change |
| sampling | 200 Hz sensor, latest sample at each message | 200 Hz contact sensor on a 1 kHz physics step: one physics step's contact force per sample, no averaging |

Ranked hypotheses:

1. **Different windows (the scored trace includes motion the feedback never watches).** The recorder keeps every ground-truth sample, the manager's peak ignores dock,
   approach, retract and stow. The same pass logs `dock failed` columns, IK branch flips and a wrist winding to -4.6 rad; a tool driven into the wall (or an obstacle) outside a
   contact segment is in the trace and not in the feedback. MuJoCo passes finish every column and never leave the contact segments in contact. Evidence: the code above, and
   the large scored peaks (583.9, 1240, 1820 N) all coming from runs that failed columns; the run with a 39.7 N feedback peak has no scored figure in this document. Does not by itself
   explain a 20 to 40 fold ratio unless the tool really is pushed past its travel.
2. **The tool is pushed past the compliant range and the contact is rigid there.** The tip is 5 N/mm over 20 mm, then 50 N/mm over 5 mm, then a joint limit (rigid). The wall,
   obstacles and floor are rigid primitives. docs/sim_gazebo.md measured 106 N quasi-static at 35 mm and "contact impacts of 1.2 to 1.8 kN for a sample" on this model; the spike
   is the constraint solver resolving a joint-limit plus contact impact inside one 1 ms step against a position-servoed arm (large effective mass, no compliance, joint effort limits
   not enforced in `gz_ros2_control`). The F/T sensor behind it reports the same load but conditioned and at a different instant, so it can read lower. Evidence: `gazebo_tags.xacro`
   (`stop_travel` 5 mm then rigid limit; damping 100 and 500 N s/m), the Limits section.
3. **Contact solver parameters are not what the SDF reads like.** The world sets only `mu`/`mu2` (and, since this change, explicit SDF-default `kp 1e12`, `kd 1`, `max_vel 0.01`,
   `min_depth 0`, restitution 0). gz-sim 8 uses dartsim by default (`<physics type="ignored">`, no engine chosen in `sim.launch.py`: `gz sim -r -s <world>`); to our knowledge (unverified) it
   solves contacts as hard LCP constraints and does not read `kp/kd/max_vel/min_depth`, so there is no soft-contact tuning knob in this world, and a contact force is whatever impulse
   the solver needs to stop the penetration within a step. MuJoCo uses a soft contact model (solref/solimp), which is the plausible reason it stays near 22 N.
4. **Step size and sampling of an impulsive force.** 1 ms step, force sampled for one step. The force of a hard impact is impulse / dt; a shorter step raises the peak, a longer
   one lowers it, and a 5 ms controller period (200 Hz) cannot see it. A peak that is one sample wide and absent in the F/T sensor is this, not a sustained load.
5. **Counting: several contact points summed, or points reported twice.** `contact_ground_truth.py` adds `body_N_wrench.force` over every point of every pair that involves the tool.
   A cylinder face on a box gives several points; if gz reports the whole-pair force on each point (instead of its share), the sum is N times too large. Evidence for: the docs'
   rigid-tool figure was 108 N for any penetration of 0.05 mm or more, i.e. independent of depth, as a constant per-point impulse would be; evidence against: none either way, the
   per-point values were never logged. This change makes it visible (see below).
6. **Other collisions on the tool link.** The sensor is on `tool_tip_link_collision` only, so the ground and other links are included only if they touch the tip: the tip against the
   obstacle boxes (the 0.04 m radius edge on a 0.1 m wall-front box), the floor (stow near the floor is not expected at z 1.0 to 1.3), or a robot link if self-collision were on (not
   checked; `self_collide` is not set). The include/exclude filter below and `contact_summary`'s `others` (not published) are there to rule it in or out.
7. **Frame and sign.** `abs(force.z)` in `tcp_link` throws away x and y; this can only make the trace lower than `|F|`, so it does not explain a larger value. Not a suspect for the size.

What this change adds (all opt-in or evaluation-only; the default sum is unchanged):

- `sim_gazebo/contact_summary.py` (ROS-free, unit-tested): the tool wrench sum with per-message statistics.
- `contact_ground_truth.py` publishes `/ft_sensor/ground_truth_info` (`[pairs, points, filtered_pairs, sum_point_norm, max_point_norm, duplicate_points]`) and takes
  `include_other` / `exclude_other` (substrings of the other collision's name; empty = every pair). Example: `ros2 run sim_gazebo contact_ground_truth.py --ros-args -p include_other:="['wall']"`
  (the launch starts the node itself: pass the parameter in `sim.launch.py` to change it for a pass).
- `record_run.py` writes `PATH.contacts.csv` beside `PATH` (`t,force_norm,pairs,points,sum_point_norm,max_point_norm,dup_points,others`), same time base as `run.csv`. `others` is the name of the collision the tool touches (several joined with `|`), from `/ft_sensor/ground_truth_others` (String); it says what was hit when a spike shows up.
- The ground and the generated wall carry an explicit `<surface>` (friction, restitution 0, contact ode with the SDF defaults), commented as believed ignored by dartsim; a test
  (`test_wall_world.py`) checks every collision of both worlds has positive friction and contact parameters, a step of at most 1 ms and the Contact system.

What to run to confirm or reject each (all in the `sim-gazebo` image; none of these has been run):

| hypothesis | run | observation that confirms it | observation that rejects it |
|---|---|---|---|
| 1 windows | a normal `run_multi_stand_pass.sh`; join `run.csv` with the manager's state/segment log by time (`segment_exec` lines carry labels) | the samples above 100 N fall in dock, approach, retract or stow segments | the largest samples are inside `press`/`stroke` segments |
| 2 past the travel | `ros2 topic echo /joint_states` during a pass and read `tool_tip_joint` and `tool_tip_stop_joint` (whether the broadcaster lists these uncontrolled joints was not checked; if not, `gz topic -e -t /world/<world>/model/<robot>/joint_state` does) | at the force peak `tool_tip_joint` is at -0.020 and `tool_tip_stop_joint` at about -0.005 (both limits) | the peak occurs with the tip joints mid-travel |
| 3 solver parameters | `gz sim -r -s --physics-engine gz-physics-bullet-plugin <world>` (or `gz-physics-bullet-featherstone-plugin` if installed) with the same pass, then again with explicit large `kp` and `kd` in the SDF | peak force changes by a large factor when the engine or `kp/kd` changes | identical trace for both engines and for different kp/kd (dartsim ignores them, as believed, and the engine is not the cause) |
| 4 step size | `max_step_size` 0.0005 and 0.002 in the world (`wall_world_gen.py` `step_size`, and `empty.sdf`), the same press script `contact_control_test.py` | the peak scales roughly with 1/step | the peak does not move with the step |
| 5 counting | the pass with the new recorder; look at `PATH.contacts.csv` | `points` > 1 with `max_point_norm` ~ `force_norm` and `dup_points` > 0, or `sum_point_norm` several times `force_norm` | `points` is 1 to 2, `force_norm` ~ `max_point_norm` at the peaks |
| 6 other collisions | the same pass with `include_other:=['wall']`, and again with `exclude_other:=['wall']` | the peak survives only without the wall filter, and `others` names something else (obstacle, ground, a robot link) | the filtered peak equals the unfiltered one |
| (sanity) quasi-static | `contact_control_test.py` as in the table above | 8.0 N at 5 mm, 105.6 N at 35 mm (unchanged by this change) | a different value means the SDF change altered the contact |

`others` (the names of the collisions summed) is returned by `contact_summary.tool_wrench_world` but is not published; to read it, call it from a short script on `/tool_contact/contacts`,
or run the include/exclude pair above. The cheapest first step is hypothesis 1 and 5: both need only a normal pass and the new `PATH.contacts.csv`.

## Limits

- Contact is compliant only through the tool tip spring (5 N/mm, 20 mm travel) and the bump stage behind it (50 N/mm, 5 mm). Past the travel the tool is
  rigid again; the quasi-static force is about 106 N at 35 mm past the wall, the contact impacts in a manager pass reach 1.2 to 1.8 kN for a sample. It settles 0.3 to 1.6 N below the target depending on the reference depth (9.69 N with the
  default 5 mm). The wall itself is still a rigid primitive. Spring and damper are plausible round numbers,
  not an identified tool.
- Joint dynamics are idealised: `gz_ros2_control` position/velocity interfaces, no gearbox
  friction, backlash, motor limits (URDF limits are not enforced) or sensor noise, bias and drift.
- The tool body and wall are rigid primitives with Coulomb friction; only the tip spring gives compliance, no
  wall material model, no wet or sticky effects.
- The gz sensor measures rigid-body joint loads including dynamic terms, so the check above is
  exact only quasi-statically.
- Base motion is a velocity-commanded planar body (see above), not wheel physics; lift mimic stages are visual only; collision uses the
  description's primitives.
- Gazebo needs the `sim-gazebo` image; it is not a rosdep dependency of the package, so the
  common `deps` image stays small.


### Two-stand pass: the obstacle in the world, and what remains (2026-11-22)

Runs on `fix/gazebo-two-stand` (main plus the recovery option, the dock-continuity option with its seed fix, the contact diagnostics and the lift-stage fix), one run each:

| run | columns done / failed | coverage | scored peak force | wall gap max | notes |
|---|---|---|---|---|---|
| stock wall with its obstacle left in the sim world | 0 / 10 | 0.0 | 1230.8 N | 81.7 mm | stand 1 not reached (the arm could not stow) |
| plain wall (no obstacle, as in the MuJoCo pass) | 2 / 8 | 0.24 | 18.1 N (feedback 23.5 N) | 6.8 mm | both stands reached; 0 start-state bound errors |

What the contact sidecar (`run.csv.contacts.csv`, 1.33 million samples over 1700 s) showed in the first run: no contact until sim time 76.6 s, then a 1400 N impact at 2 points, afterwards a constant 3 to 6 N for the remaining 1600 s (the tool stuck against something), 1.5 % of the samples above 100 N, per-sample point counts of 1 to 3 and a sum of per-point norms equal to the reported force within 1 % (so the points are not double counted). The Gazebo script kept the stock wall's obstacle in the simulated world (moved along the wall) while the planner's scene never contains it, and the MuJoCo pass uses the plain scenario: the arm drove into an obstacle the planner did not know about. The script now builds a plain wall (`MULTI_STAND_OBSTACLES=1` keeps the obstacle). This confirms hypothesis 6 of the contact analysis above (a collision other than the tool-wall pair) and rejects hypothesis 5 (counting); the 1400 N spike is a hard impact.

Still failing in the plain-wall run (8 of 10 columns): `MoveGroupInterface::plan() failed or timeout` 23 times with 62 `Failed to fetch current robot state` and 107 `No state update received within 100ms` from the current state monitor (the joint states reach MoveIt late or not as a full set; a possible link to the new state-only stage joints is not checked); 16 times `docked N m off the standoff pose, not pressing from there` (the Cartesian dock path ends short); collision truncation at `arm_forearm_link <-> arm_wrist_{2,3}_link`. The dock continuity selector rejected the first dock of each stand (its reference is the stow pose, a different branch by construction) and fell back to the seeded IK; the recovery option refused its jog ("too far") in some cases. Not run yet: the same pass with PR #184 (tool pad in the planner model, a contact exclusion that works).

### Two-stand plain wall: what the run log showed, and the fixes (2026-11-22)

Read from the plain-wall run's `manager.log` and `sim_launch.log` (10 columns, 2 of 10 done, peak 18 N):

- **The current-state-monitor timeouts and the plan failures behind them.** Every `Didn't receive robot state ... latest received state has time 0.000000`
  (62 of them, never any other value) is the `MoveGroupInterface`'s own state monitor on the backend node `motion_planner_backend`, which nothing spins:
  it never receives a `/joint_states` message. `move_group` then planned from its own state, and 20 of the 62 plan requests were refused by the
  `CheckStartStateBounds` adapter (`Joint 'lift_joint' ... outside bounds by -2.2e-14`, the lift read at its lower stop). The planner clamps the start
  into the joint bounds, but only on the path that got a state from that monitor. `OmplPlanner` now reads the live state from the planning scene monitor
  first (the one `CartesianPlanner` already uses, which has its own spinner), clamps it, and falls back to the `MoveGroupInterface` state only without
  it. The joint states themselves were never starved (`/joint_states` reaches `wait_arm_settled.py` and the manager's own subscription).
- **Docks ending off the standoff.** All 16 `docked N m off the standoff pose` warnings read 0.027 to 0.108 m with 0.0 to 0.7 deg, after a dock segment
  of 7 trajectory points over 0.52 s. The tool track in `run.csv` still moves 6 cm in the second after the check (x 0.87 to 0.94 m between 167.0 and
  168.0 s, check at about 167 s), so the arm trails its trajectory by more than the fixed 0.5 s the check waits. New manager parameter
  `tcp_settle_timeout_s` (default 0 = the old fixed wait; the Gazebo pass sets 4 s, `MULTI_STAND_TCP_SETTLE`): the approach and dock checks then wait
  until the tool position changes by less than `tcp_settle_tolerance_m` (2 mm) over 0.4 s, at most that long, before comparing.
  **Premature "settled" (gazebo-tall-fixed3, stand 0, 10 columns, 2 of 10 done).** Under `jtac_position_only` the joint loop is first order with a 10 s time
  constant, so a tool 5 cm from its goal moves only about 2 mm in 0.4 s: the 2 mm check declared it settled ("tool settled after 4.4 s") while it was still
  converging, and every dock was then judged 4 to 6 cm off the standoff (limit 2 cm) with the lift at 0 and shoulder/elbow 0.17 to 0.19 rad short of the MuJoCo
  run's joints. `MULTI_STAND_TCP_SETTLE_TOL` (`tcp_settle_tolerance_m`, default 0.002 unchanged) with `MULTI_STAND_TCP_SETTLE=60` waits for the arrival
  (0.5 mm per 0.4 s corresponds to about 1.2 cm left). Not run yet.
- **Forearm and wrist collision.** In the first rerun (the two fixes above only) every plan failed at the first dock: its joint goal (wrist 1 at -4.25 rad)
  had `arm_forearm_link` against `arm_wrist_2_link` in contact ("Unable to sample any valid states for goal tree"), and after a drive to another branch
  79 of 140 plan requests were refused by `CheckStartStateCollision` with the same pair (51 more with `arm_upper_arm_link` against `lift_carriage_link`),
  64 Cartesian truncations at that pair. The UR matrix (`srdf/acm_ur*.xacro`, from `scripts/generate_acm.py`, `arm_never_pairs`) now lists the forearm
  against wrist 2 and wrist 3 as `Never`: the wrist 1 link separates them on the real arm, and the description's cylinders overlap at angles the arm reaches.
  Not changed: `arm_upper_arm_link` against `lift_carriage_link` (a pair that can touch for real).

| run (plain wall, two stands, 10 columns, same script and options) | columns done / failed | coverage | scored peak | feedback peak | in band | result |
|---|---|---|---|---|---|---|
| before (`fix/gazebo-two-stand` tree) | 2 / 8 | 0.24 | 18.1 N | 23.5 N | n/a | fails |
| start state from the scene monitor + tool settle (no matrix change) | 0 / 10 | 0.0 | none | none | n/a | fails (start and goal states in forearm/wrist contact) |
| + forearm/wrist `Never` pairs | 10 / 0 (columns 3 and 4 retried once after docking 0.07 and 0.04 m off) | 1.000 (2790 of 2790 cells) | 872.5 N | 33.5 N | 0.876 | scorer passes (RMS error 9.7 N, wall gap max 18.9 mm) |

One run each. The 872.5 N is a single episode at sim time 399.9 to 401.2 s (32 samples above 350 N, 774 above 100 N of 282663), on stand 1 (y 0.48 to 0.59 m,
z 1.18 to 1.27 m); the feedback peak of the pass was 33.5 N. Not investigated, and one run does not show the pass is stable.

### Queued visible runs (maintainer tooling)

`docker/tools/gazebo-infra/` holds the wrappers used to run the two-stand pass visibly through a one-at-a-time job queue:
`gz_queue.sh <prio> <name> <worktree> [VAR=val ...]` writes a job, `gz_run.sh` builds in the `sim-gazebo` image (shared ccache, per-lane
build volumes), waits for the host's memory slots, runs `run_multi_stand_pass.sh` with `gui:=true` and the `MULTI_STAND_*` knobs from the
environment, and writes `<name>_out`. The host layout is set by `MP_INFRA` (default `$HOME/mp-infra`: `cp/` for outputs, `jobs/`, `cctool`), `MP_REPO` (default `$HOME/Motion-Planner`, for `docker/tools/hostwatch`) and `SIMQ_ADD` (the queue's add script); `gz_in.sh` is the in-container driver the run script mounts from `$MP_INFRA/cp`. Copy and adapt.

The sim container runs as `--user 1000:1000` with `--gpus all`, `NVIDIA_DRIVER_CAPABILITIES=all`, `__GLX_VENDOR_LIBRARY_NAME=nvidia` and
`__NV_PRIME_RENDER_OFFLOAD=1`, so the Gazebo GUI renders on the NVIDIA GPU of a hybrid-graphics laptop. `MULTI_STAND_TCP_SETTLE_TOL` (default 0.002 m) is the arm-arrival tolerance next to
`MULTI_STAND_TCP_SETTLE`: with the position loop's 10 s time constant a larger settle time and a tighter tolerance make the dock check
wait for the arm instead of rejecting a pose it is still approaching.

### Which phase the Gazebo force spikes are in (gain 2, one wall, 2026-11-26)

`w1-gz-onewall-gain2` (plain wall, position gain 2, 10/10 columns): 36 samples above 500 N, peak 4175 N. The contact points confirm a real impact (at the peak: 1 pair, 4 points, largest point 3320 N, sum 6529 N), and the tool did not move during the burst. Sim time was aligned to the manager's segment log through the `docked_wall_column_4` pose (tcp 0.998 0.748 1.009 at run.csv t=79.5). Samples above 300 N by phase: `dock` of column 4 (32 samples, the 4175 N peak: the dock move brings the tool to the wall at about 0.2 m/s and the tip arrives at x 0.993 against a wall at 0.98), `approach` of column 4 (105 samples, peak 1007 N at z 2.1) and `approach` of column 0 (475 samples, peak 756 N). Forces during an approach are a contact in free space, so something other than the wall is touched there; the new `others` column names it in the next run. Not yet explained: why the approach of column 0 touches anything.

`GZ_PASS_JOINT_LOG=1` in `run_multi_stand_pass.sh` records the joint positions (`/joint_states`, about 10 Hz) to `joint_track.csv` (`scripts/joint_track_log.py`; columns `t,<joints>,base_x,base_y,base_yaw`: `t` is wall seconds since the recorder started, the base pose is `base_footprint` in `odom`, and `joint_track.csv.start.json` holds `{"wall_start", "clock": "wall"}`, so `collision_audit` can apply the stage windows of the wall-stamped manager.log). Use it when the arm stops short of a commanded pose or a force spike needs the joint motion next to it. The controller publishes no controller_state topic, which is why the recorder reads `/joint_states`.
