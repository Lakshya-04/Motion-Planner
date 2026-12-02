---
type: Reference
title: joint_impedance_core
description: Package README for the ROS-free joint-space impedance law -- stiffness and damping about a desired position, an optional bias (gravity) torque, torque saturation, a null-space posture term and an engagement ramp.
tags: [impedance, torque-control, gravity-compensation, null-space, ros-free-core, package-readme]
status: experimental
---

# joint_impedance_core

## Purpose

The math of a joint-space impedance controller, for arms that take joint torques:

```
tau = -Kp (q - q_des) - Kd (qd - qd_des) + bias
```

with diagonal `Kp`, `Kd`. `bias` is supplied by the caller: [`gravity_core`](../gravity_core/README.md) (gravity), MuJoCo's
`mj_rne` (gravity and Coriolis, see `sim_mujoco/effort_bias.py`), or the hardware's own estimate. Written from the published
equation; the design reference studied is in `docs/development_plan.md`, section 8 (no code taken from it).

## Tier

ROS-free core (`docs/package_layout.md`). Eigen only. Builds and tests with ROS not sourced
(`docker/tools/run_host_core_tests.sh`, manifest entry `joint_impedance_core`).

## Inputs and outputs

| Piece | Input | Output |
|---|---|---|
| `impedanceTorque` | Kp, Kd, q, qd, q_des, qd_des | the PD torque, no limits |
| `JointImpedance::engage(q)` | measured q (optional starting torque for the slew limiter) | desired position := q, gain ramp restarts at 0, so the first torque is the bias alone |
| `JointImpedance::setTarget(q_goal, T)` | goal, duration | minimum-jerk path of the desired position; its velocity feeds the damping term |
| `JointImpedance::step(Input, dt, tau)` | q, qd, optional bias, optional Jacobian (and joint inertia) | torque; `Ok`, `Saturated` (a joint hit `tau_limit`) or `InvalidInput` (torque 0: size mismatch, non-finite, not engaged, dt <= 0) |
| `nullSpaceProjectorT` | Jacobian, optional inertia, damping | `N^T`: a torque `N^T tau` produces no task-space force. Euclidean `I - J^T (J J^T + l^2 I)^-1 J`, or dynamically consistent `I - J^T L J A^-1` with `L = (J A^-1 J^T + l^2 I)^-1` when `A` is given |

Parameters (`Params`): `kp`, `kd`, `tau_limit` (per joint, required, > 0: use the URDF effort limit), optional `posture_kp`,
`posture_kd`, `q_posture` (a pull toward a preferred configuration, applied through the projector, only when a Jacobian is
passed), `projector_damping`, `ramp_time` (smoothstep on Kp, Kd and the posture gains after `engage`, 0 = off), `ramp_bias`
(default false: the bias is applied in full at once, so an engaged arm floats instead of dropping), `tau_rate_limit` (N m/s,
0 = off). Order inside `step`: PD + posture (gain-scaled), plus bias, then saturation, then the slew limit.

## Limits

- Joint space only. Task-space impedance (`tau = J^T F`) is not here; the posture term needs a Jacobian from the caller.
- Torque saturation is a clamp, not an anti-windup scheme (there is no integrator).
- Passivity and stability against a contact stiffness are not analysed. Not run on hardware or in a simulator.

## Tests

`joint_impedance_test` (17 gtests): the law by hand, bias-only first torque after `engage`, saturation including the bias, ramp
monotone from zero, minimum-jerk target (midpoint, end velocity), slew limit, invalid input, parameter checks, both projectors
(`J N = 0`, idempotent), posture and bias together, a closed-loop critically damped joint settling on a goal under gravity
with the feed-forward.
