# cartesian_tracking_controller

A chainable ros2_control controller that moves the tool contact point to a reference pose with joint velocity commands. It is a thin plugin around `diff_ik_core::CartesianTracker` (see `docs/development_plan.md`, section 10): the controller reads joint positions, gets the flange pose and Jacobian from `kinematics_interface` (KDL), and hands them to the tracker.

## Tier

ROS node or plugin (pluginlib `controller_interface::ChainableControllerInterface`).

## Inputs and outputs

- Plugin `cartesian_tracking_controller/CartesianTrackingController` (`cartesian_tracking_controller.xml`).
- State interfaces: `<joint>/position` for every joint in `joints`, plus the F/T sensor's interfaces when the force regulator is on.
- Command interfaces: `<joint>/velocity` (required) and optionally `<joint>/position` (the tracker's integrated next position; while holding, the position at the start of the hold).
- Reference, in the kinematics base frame (frame ids are not checked):
  - `~/reference_pose` (`geometry_msgs/PoseStamped`): wanted contact pose.
  - `~/reference_twist` (`geometry_msgs/TwistStamped`): feedforward, optional; none or stale means zero.
  - Chained: the same 13 values as exported reference interfaces `<controller>/pose.position.{x,y,z}`, `pose.orientation.{x,y,z,w}`, `twist.linear.{x,y,z}`, `twist.angular.{x,y,z}`. Topics are ignored while chained.
- `~/tool_offset` (`std_msgs/Float64MultiArray`, `[x y z roll pitch yaw]`, flange to contact): swapped in at the start of the next update. Wrong size or non-finite is ignored with a warning.
- `~/plane_measurement` (`std_msgs/Float64MultiArray`, `[nx ny nz standoff_error ax ay az]`, see `planeServoTwist`): only read when `plane.enabled` is true; a missing or stale one switches the servo off for that step.
- `~/target_force_n` (`std_msgs/Float64`, >= 0, reliable and transient-local) and `~/contact_phase` (`std_msgs/Bool`, same QoS): the wanted normal force and the contact-phase gate of the force regulator (below). Same names the manager uses for JTAC; `trajectory_reference_bridge` forwards them.
- `~/diagnostics` (`std_msgs/Float64MultiArray`, labels in `layout.dim`): `[status, position_error, orientation_error, sigma_min, twist_scale, joint_limit_margin, normal_force, force_speed, force_offset, posture_error]`. Entries 1 to 9 are NaN while holding; entries 6 to 8 are also NaN while the force regulator is off or not acting; `posture_error` (norm of planned minus measured joint positions, rad and m mixed) is NaN without a fresh posture target or with the posture term off.
- `~/posture_reference` (`sensor_msgs/JointState`, names and positions, optional; mapped by name, so the sender's joint order does not matter): the joint configuration the null space should be pulled towards. `trajectory_reference_bridge` publishes the plan's joints at the current reference time. See Posture below.

Posture. The task is the contact pose only, so with a redundant chain (lift plus a 6-joint arm) the minimum-norm solution has no preference for where in the null space it ends up, and over a long approach the redundancy drifts from the configuration of the (collision-free) plan: folded wrist, large tilt, self-contact. With a fresh `~/posture_reference` the controller adds `posture.gain * (target - q)`, limited to a norm of `posture.max_speed`, as a secondary joint velocity (`diff_ik_core::JointPostureCost`, a null-space cost): it is projected with the undamped projector of the task Jacobian, so the tool moves by at most `rank_tolerance` times its size, and it is scaled back first when joint velocity limits are tight. Defaults are conservative (0.5 1/s, 0.1 rad/s or m/s): the posture only ever uses the motion the task leaves free, and nothing is pulled when the target is older than `posture.timeout` seconds (then the behaviour is that of before: the task alone). `posture.gain: 0` switches it off. A message that lacks one of the controller's joints, or has a non-finite position, is ignored with one warning. For continuous joints the error is the shortest angular difference, so a wrapped angle is not pulled the long way round.

Status codes: 0 ok, 1 no reference yet, 2 stale reference, 3 invalid reference (non-finite, zero quaternion), 4 kinematics failed, 5 tracker rejected its input, 6 bad joint state. Anything but 0 holds: velocity 0, position held. The reference is stale after `reference_timeout` seconds without a new pose (<= 0 turns it off). Messages from before activation are ignored.

## Parameters

`joints` (ordered, lift first when present, at most 8), `command_interfaces` (`velocity`, `position`), `kinematics.base`, `kinematics.tip`, `kinematics.alpha`, `kinematics.plugin_name`, `kinematics.plugin_package` (tip is the flange), `tool.xyz`, `tool.rpy`, `max_linear_twist`, `max_angular_twist`, `feedback.kp_linear`, `feedback.kp_angular`, `feedback.max_linear`, `feedback.max_angular`, `plane.enabled`, `plane.kp_distance`, `plane.kp_tilt`, `plane.max_linear`, `plane.max_angular`, `sigma_threshold`, `lambda_max`, `joint_weights`, `joint_acceleration_limits` (empty = unlimited), `position_margin`, `reference_timeout`, `diagnostics_rate`, `posture.gain`, `posture.max_speed`, `posture.timeout`, `ft_sensor.name`, `force.kp`, `force.ki`, `force.target_n`, `force.deadband_n`, `force.max_speed`, `force.max_offset`, `force.filter_tau`, `force.contact_force_n`, `force.free_space_speed`, `force.release_speed`, `force.reading_offset_n`, `force.normal_tool_axis`, `force.gate_on_phase`. Position and velocity limits come from the URDF (a joint without a velocity limit fails configure). `dt` is 1 / update rate. All are read at configure; only the tool offset changes at run time. `config/cartesian_tracking_controller.yaml` is an example for the demo robot.

Configure checks that `joints` equals the movable joints from `kinematics.base` to `kinematics.tip`, in order.

## Normal-force regulation

Opt-in, off while `force.kp` and `force.ki` are 0 (then no sensor is needed and the behaviour is the position-only one). With a gain set, `ft_sensor.name` is required and configure fails without it. The wrench is read in tool axes with +Z into the wall, `F = -force.z + force.reading_offset_n` (JTAC's convention). While the contact phase is true (`~/contact_phase`, or always with `force.gate_on_phase: false`), `diff_ik_core::NormalForceRegulator` turns the force error (filtered, with a deadband) into a normal-axis velocity, clamped by `force.max_speed`, and its integral into an offset of the reference, clamped by `force.max_offset`; the controller adds both to the reference pose and twist along the measured contact normal. Out of the contact phase, with a bad wrench or while holding, the offset decays at `force.release_speed`. Math, tuning and limits: `docs/ft_sensing.md`, "Normal-force regulation on cartesian_tracking_controller". Core tests: `diff_ik_core/test/normal_force_regulator_test.cpp`; the controller wiring is not unit-tested and has not been run in a simulator.

## Dependencies

`diff_ik_core`, `controller_interface`, `kinematics_interface` (+ `kinematics_interface_kdl` at run time), `realtime_tools`, `semantic_components`, `urdf`, `geometry_msgs`, `std_msgs`.

## Tests

```bash
colcon test --packages-select cartesian_tracking_controller
```

`test_cartesian_tracking_controller`: the controller is loaded with hand-made interfaces on the demo URDF of `compliant_trajectory_controller` (read from the source tree). It covers configure and activate, a wrong joint order, a constant twist (the commanded joint velocities times the contact Jacobian give the twist, diagnostics filled), a wrong against the right tool offset and the hot swap from the wrong to the right one, a NaN pose and a NaN twist holding (velocity 0, position held), a stale reference, the posture target (shown in diagnostics, ignored when mis-sized, dropped when stale, contact point unchanged), and chained mode giving the same commands as the topic path.

## Status and limits

- The force regulator wiring (sensor read, topics, reference shift) has no controller test and no simulator run; only the ROS-free core is tested.
- Simulation-only math: no simulator run, no controller_manager run, no hardware. The tests step `update()` by hand with fixed joint positions (no plant), so nothing closes the loop.
- No stability analysis (contact stiffness, loop delay, discretisation).
- No null-space costs are set, so the redundancy (lift plus arm) is used for the minimum-norm solution only.
- Real-time behaviour is not measured. `CartesianTracker::step` does not allocate (see `diff_ik_core`); the KDL calls, the Eigen temporaries in the controller and the diagnostics path were not checked.
- Frame ids on the reference are not checked, and the orientation is read as an `x y z w` quaternion and normalised.
- Not covered by tests: the plane servo path, the plane measurement topic, joint limit behaviour near a stop, the position command interface beyond the hold check, a joint list with a continuous joint.
