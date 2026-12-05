# trajectory_reference_bridge

Serves the `follow_joint_trajectory` action the manipulation manager calls and turns the joint trajectory into Cartesian references for `cartesian_tracking_controller` (`reference_pose`, `reference_twist`). The controller has no trajectory action; this node is the missing bridge between the two.

## Tier

ROS node (`trajectory_reference_bridge_node`) around a ROS-free core (`bridge_core.hpp`, Eigen and `diff_ik_core` only, host gtests).

## What it does

1. A goal arrives: joint names are checked against `joints` (any order, reordered), times must be increasing and finite, positions finite. Else the goal is aborted with `INVALID_JOINTS` / `INVALID_GOAL`.
2. At `rate` Hz (set it to the controller's update rate) the trajectory is sampled: cubic Hermite between two points that both carry velocities, linear otherwise, held at the ends.
3. The sample goes through forward kinematics (`kinematics_interface`, KDL, base to `kinematics.tip` = the flange, the same chain as the controller) and `diff_ik_core::toolPoseFromFlange` with `tool.xyz` / `tool.rpy` (**must equal the controller's tool offset**; the sim launches copy it from the controller's parameters). The pose goes out on `/<controller_name>/reference_pose`. The twist (`reference_twist`) is the time derivative of that pose by a second-order difference of FK samples (central inside, one-sided within a step of the ends), so no Jacobian is needed here.
4. Feedback (`desired`, `actual`, `error` in joint space) is published every step. `actual` comes from `joint_states`; a joint state older than `joint_state_timeout` counts as missing.
5. Result: after the trajectory time the goal succeeds when the contact point is within `goal_position_tolerance` / `goal_orientation_tolerance` of the last reference. It is aborted with `GOAL_TOLERANCE_VIOLATED` when that does not happen within the goal's `goal_time_tolerance` (`default_goal_time_tolerance` if the goal gives 0, so a goal never hangs) or when there is no joint state to check. `path_position_tolerance` / `path_orientation_tolerance` (0 = off) abort with `PATH_TOLERANCE_VIOLATED` while running.
6. Cancel and abort publish one hold reference (the measured pose, zero twist) so the controller stops there at once and not when its reference goes stale. A new goal preempts the running one (the old one is aborted). With no joint state no hold reference can be made; the controller then holds when its `reference_timeout` expires.

Tolerances are in task space on purpose: the controller tracks the contact pose, and the redundant joints (lift plus arm) can end away from the goal's joint values. The goal's per-joint `path_tolerance` / `goal_tolerance` are only checked with `use_joint_tolerances: true`.

## What the manager additionally asks of a controller, and what happens here

The manager (`manipulation_manager_node.cpp`) takes everything from one name, `controller_name`: the action `/<name>/follow_joint_trajectory`, the topic `/<name>/target_force_n` (`std_msgs/Float64`, contact strokes) and parameter calls on `/<name>` (`admittance.selected_axes`, a bool array, set around contact strokes). Point `controller_name` at this node (`trajectory_reference_bridge`, what `MULTI_STAND_ARM_CONTROLLER=cartesian_tracking` does): the action is served, the parameter is declared and accepted, the topic is subscribed.

**Force regulation lives in the controller.** This node has none of its own. It forwards `target_force_n` to `/<controller_name>/target_force_n` and publishes the contact phase (`std_msgs/Bool`, true while any axis of `admittance.selected_axes` is true) to `/<controller_name>/contact_phase`, both reliable and transient-local. `cartesian_tracking_controller` acts on them only when its `force.kp` / `force.ki` are above 0 and an F/T sensor is configured (default: off, so a contact stroke runs position only, to the planned press depth). See the controller README, "Normal-force regulation".

## Parameters

`joints`, `kinematics.{plugin_name,plugin_package,base,tip,alpha}`, `tool.{xyz,rpy}`, `robot_description`, `controller_name` (`cartesian_tracking_controller`), `frame_id` (header of the references, not checked by the controller), `rate`, `goal_position_tolerance`, `goal_orientation_tolerance`, `path_position_tolerance`, `path_orientation_tolerance`, `default_goal_time_tolerance`, `use_joint_tolerances`, `joint_state_timeout`, `gate_enabled`, `gate_error_low`, `gate_error_high`, `max_goal_wall_time_factor`, `stall_timeout`, `stall_min_progress`, `posture_reference_enabled`, `diagnostics_timeout`, `admittance.selected_axes`. `config/trajectory_reference_bridge.yaml` is the demo-robot example.

## Tracking gate

The controller limits the twist it follows (`max_linear_twist`, `max_angular_twist`) and scales the whole twist down when the reference asks for more, so an arm can be slower than the trajectory clock and, without feedback, the lag grows until the goal times out. The bridge therefore subscribes to `/<controller_name>/diagnostics` (`std_msgs/Float64MultiArray`, `data[1]` position error in m, `data[2]` orientation error in rad, both against the same reference) and runs the trajectory clock at a rate in [0, 1]: 1 at or below `gate_error_low`, 0 (hold the reference) at or above `gate_error_high`, linear between; the worse of position and orientation decides, the clock never runs backwards, and the published `reference_twist` is scaled by the same rate. The goal time tolerance counts from the moment the trajectory clock reaches the end, and `max_goal_wall_time_factor` times (duration + goal time) of wall time is an absolute cap that aborts a goal whose arm never catches up. A missing, stale (`diagnostics_timeout`) or NaN diagnostics message means no gating (one warning), not a hold. `gate_enabled: false` restores the old wall-clock behaviour. No-progress abort: with the gate (nearly) closed, that is a clock rate of 0.05 or less, for `stall_timeout` seconds (default 20, 0 = off) while the tracking error (position plus orientation, m + rad) has not fallen by `stall_min_progress` (0.005) in that time, the goal is aborted with `PATH_TOLERANCE_VIOLATED` and a message that starts "arm stalled", instead of waiting for the wall time cap. Re-opening the gate or any progress restarts the timer, and the check is off while the contact phase is on (`admittance.selected_axes` with any axis selected: a force-limited stroke may legitimately lag the reference for long); it starts counting when the phase ends; without diagnostics nothing is checked. Posture: each step the bridge also publishes the planned joint positions at the reference time on `/<controller_name>/posture_reference` (`sensor_msgs/JointState`, names from `joints`, so the controller maps by name; `posture_reference_enabled`), which the controller uses as a null-space posture target so lift and arm redundancy stay near the plan; no message is sent for the final hold, so the controller drops the target after its `posture.timeout`. The defaults (0.02 / 0.10, stall 20 s) are untuned: not run closed loop, in no simulator.

## Tests

`test/bridge_core_test.cpp`, 26 gtests (3 for the stall abort: abort after the timeout, progress or reopened gate restarts it, off without timeout or diagnostics) (10 for the tracking gate: rate law, no gating at low error, hold at high error, partial rate, twist scaling, no backwards clock, recovery then success, wall time cap abort, stale diagnostics, gate off): sampling (reordering, Hermite derivative, linear, ends, bad goals), reference pose against the FK of a lift-plus-6R DH chain (`diff_ik_core/test/chain_helper.hpp`) with a tool offset, twist against contact Jacobian times joint velocity, success, goal timeout and the hold reference, missing joint state, path tolerance, optional joint tolerances, cancel (with and without a joint state), rejected goals.

```bash
docker/tools/run_host_core_tests.sh -k bridge_core
```

## Status and limits

- Not run in a simulator or on hardware. The ROS node was **not compiled** (the build host has no ROS); only the core is built and tested, with g++ and gtest.
- No force regulation (above).
- The reference jumps to the first point at once: if the arm is far from the first point of the trajectory the controller's feedback limits pull it there while the trajectory time runs, and a path tolerance may trip. The manager starts strokes from the current state.
- Single-threaded node, one goal at a time. The twist is a finite difference of the sampled trajectory, not the planner's own velocity.
- Frame ids are not checked; references are in the kinematics base frame, like the controller's.
