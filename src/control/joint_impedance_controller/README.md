---
type: Reference
title: joint_impedance_controller
description: Package README for the ros2_control joint impedance controller that writes joint efforts around joint_impedance_core, with an optional null-space posture term. Not compiled or run yet; needs an effort command interface.
tags: [impedance, ros2-control, effort, torque-control, package-readme]
status: experimental
---

# joint_impedance_controller

## Purpose

A `controller_interface::ControllerInterface` plugin around [`joint_impedance_core`](../joint_impedance_core/README.md): joint
stiffness and damping about a desired position plus a bias torque, written to the joints as efforts.

**Status: written to the Jazzy ros2_control API used by `cartesian_tracking_controller`, but never compiled, loaded or run.**
The host used to write it has no Jazzy ros2_control headers (only Humble, whose API differs). It has no gtest yet. The law
itself is tested in `joint_impedance_core`.

## Tier

ROS node or plugin (pluginlib `controller_interface::ControllerInterface`, `joint_impedance_controller.xml`).

## Inputs and outputs

- Command interfaces: `<joint>/effort`. **The driver must export them.** The current MuJoCo plugin exports position and
  velocity only; the Gazebo setup exports effort for the arm joints only with `arm_controller:=joint_impedance`
  (`docs/sim_gazebo.md`, "Effort interfaces"; written, never run); a UR driver in position mode has none. On a real arm this needs a torque or current command mode.
- State interfaces: `<joint>/position`, `<joint>/velocity`, and `<joint>/<bias.interface>` when `bias.source` is `interface`.
- `~/bias` (`std_msgs/Float64MultiArray`, sensor QoS), only with `bias.source: topic`: one torque per joint in `joints` order,
  for example from `gravity_core` or the MuJoCo `mj_rne` helper. Never received: PD-only (status 3). Older than
  `bias.timeout`: `update` returns `ERROR` after writing zero, so the controller manager stops it (a stale gravity term must
  not keep driving torques).
- `~/target` (`std_msgs/Float64MultiArray`): a goal for the desired positions, one per joint; reached by a minimum-jerk move of
  `target_duration`. Messages from before activation are ignored; wrong size or non-finite is ignored with a warning.
- `~/diagnostics` (`std_msgs/Float64MultiArray`): `[status, gain_scale, max_abs_torque]`. Status 0 ok, 1 a joint saturated,
  2 bad joint state (torque 0 that cycle), 3 no bias yet, 4 the posture Jacobian failed (torque 0 that cycle).
- On activation the desired position is the measured one and the gains ramp from zero over `ramp_time`, so the first effort
  is the bias alone. Deactivation writes zero effort.

## Parameters

`joints`, `kp`, `kd` (one value for all joints or one per joint), `effort_limits` (required, no default), `ramp_time`,
`ramp_bias`, `torque_rate_limit`, `bias.source` (`none`, `topic`, `interface`), `bias.interface`, `bias.timeout`,
`target_duration`, `diagnostics_rate`. `config/joint_impedance_controller.yaml` holds example gains.

Null-space posture term, **off by default** (`posture.enabled: false`; nothing changes unless it is turned on):
`posture.kp`, `posture.kd` (one value or one per joint; empty `kd` means no damping), `posture.q` (preferred position per
joint, required), `posture.projector_damping`, and `kinematics.plugin_name`, `kinematics.plugin_package`, `kinematics.base`,
`kinematics.tip`, `kinematics.alpha`. The torque `-Kp_post (q - q_post) - Kd_post qd` is projected with the Euclidean
null-space projector of the Jacobian of the chain `kinematics.base` to `kinematics.tip` (KDL through `kinematics_interface`, as in
`cartesian_tracking_controller`), so it exerts no force along that chain's task space; the gains follow the engagement ramp.
The chain must contain exactly the controller's `joints` (the Jacobian needs one column per joint); a lift in the chain breaks it.
Jacobian failure writes zero torque for that cycle (status 4).

## Verified and not verified

Verified on a host without ROS 2 Jazzy: the law and the posture term in `joint_impedance_core` (gtests in the host manifest:
posture off by default, null-space property, ramp, damping, singular Jacobian, parameter validation); the parameter names in the
yaml against the names this plugin declares, and the Gazebo xacro/launch/config wiring, by Python tests that read the sources
and render the description (`sim_gazebo/test/test_arm_controller_joint_impedance.py`).

Not verified: this plugin has not been compiled (including the `kinematics_interface` posture code added later), loaded, or
run; no controller gtest; no simulator run of any kind; nothing on hardware. Not done: task-space impedance, inertia shaping
(the plugin has no inertia matrix, so the projector is Euclidean), a stability analysis against contact stiffness.
