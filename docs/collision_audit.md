# Collision audit (offline, planning model)

An honest "0 collisions" for a simulated run needs a collision check the simulators cannot give: Gazebo cannot measure
robot self contact (enabling `self_collide` on the model crashes `gz sim`; the telescopic lift stages overlap by design, 14.7 cm
deep, and ODE explodes) and has no arm-link-against-world log. `collision_audit` replays the run's recorded joint states
against the planning model instead, offline and on files, with no simulator and no ROS graph.

Package `src/simulation/collision_audit`: a ROS-free core (`joint_log`, `scene_spec`, `sampling`, `segments`, `report`; 12 host
gtests in `test/collision_audit_core_test.cpp`, registered in `docker/tools/host_core_tests.manifest`), the checker
`collision_audit` (moveit_core `PlanningScene` + FCL; builds with colcon only, it needs MoveIt) and the launcher
`scripts/collision_audit.py`.

## Use

    ros2 run collision_audit collision_audit.py RUN_DIR [--profile P | --urdf F --srdf F] [--wall-scene F | --scene-pcd F]
                                                [--joint-log F] [-- --padding 0.01]

Reads from the run directory: `joint_track.csv` (or makes it from MuJoCo `run_film.npz`), `manager.log`, a scene
(`room_scene.json`, else `data/smoke_wall_scene.json`, else `data/wall_pass_coverage_scene.json`; a `{"data": "<json>"}` wrapper such as
`wall_scene_odom.yaml` is unwrapped). Writes `collision_audit_segments.json` (the stage windows) and `collision_audit.json`. The launcher builds
the URDF and SRDF with xacro unless `--urdf/--srdf` are given. Exit codes: 0 clean and verified, 1 collisions, 3 clean but not verified, 2 bad input.

The inputs a run must have recorded:

| run | joint log | how |
|---|---|---|
| Gazebo | `joint_track.csv` + `.start.json` | `GZ_PASS_JOINT_LOG=1` (`joint_track_log.py`, about 10 Hz; columns `t,<joints>,base_x,base_y,base_yaw`, the base pose from TF `odom` to `base_footprint`) |
| MuJoCo | `run_film.npz` | `MULTI_STAND_FILM=1` (`render_run.py record`: joint states with sim stamps and the base pose); the launcher converts it to the same CSV |

One format: `t` seconds, one column per joint, optional `base_x,base_y,base_yaw` (the base_footprint pose in the scene's world
frame), and the sidecar `{"wall_start": wall clock of t = 0}` as `run.csv.start.json` does. For a MuJoCo run `t` is the sim stamp minus the
first force stamp, the `t = 0` of `run.csv`, so its `run.csv.start.json` is the sidecar.

## What is checked

- Model: URDF collision geometry of the planning description, with the SRDF's allowed-collision matrix as the only ACM (the
  lift stages and adjacent links are allowed there; nothing is added). Robot padding: 0 m unless `--padding M` is given; the value is in the output.
- Scene: each wall of the scene file is a box 0.1 m thick behind its face (`--wall-thickness`), named `room_<name>` (a room scene) or
  `wall_<id>`; with `--scene-pcd` the occupied voxels of an ASCII pcd (`--pcd-resolution`, default 0.02 m) are boxes in one object `scene_cloud`.
  The scene is in the world (odom) frame; for each state the boxes are moved into the robot's root frame by the inverse of the base pose, so a
  base that moves between stands is handled. Without base columns the base is taken at the origin (or `--base-pose X Y YAW`), and the audit says
  it is not verified.
- Every recorded state, and between two recorded states the pose is interpolated linearly (joints, and base x, y, yaw) in steps of at most
  1 cm of TCP travel (`--max-tcp-step`), 0.01 rad of any joint (`--max-joint-step`), 1 cm of base travel and 0.01 rad of yaw, so a graze between samples is
  found. A gap is capped at 5000 steps (`capped_gaps` counts them).
- Allowed: the tool link (`--tool-links`, default `tool_mount_link`) against the scene object the stage names, while the manager runs a contact stage
  (`contact, press, connector, retract, unload`). The windows come from `manager.log` through `sim_mujoco/collision_score.py` (`parse_manager_log`,
  `stage_windows`: exit trail 3 s, bridge gap 5 s, margin 1 s), the launcher writes them to `collision_audit_segments.json`. A stage whose label names no room
  face may touch `--target-regex` (default `^wall_`). The pad is a collision shape of `tool_mount_link`, so a touch by the mount body in the same stage is also allowed.

An event is one onset of a pair: it lasts while the pair is in contact in consecutive checked states, a pair that separates and touches again is a new event.
Types: `self`, `link_world`, `tool_non_target` (inside a window, wrong object), `tool_target_outside_stage`.

## Output

`collision_audit.json`: `schema` (`collision_audit/1`), `count` (events), `events[{t, wall_t, pair, type, depth, duration_s, segment}]` (`t` seconds of the joint
log, `segment` the manager segment at the onset or `between_segments`), `checked_states` (recorded states), `interpolated_states`, `model`
(`planning_scene_acm`), `passed` (count is 0), plus `verified` and `unverified_reasons`, `by_pair`, `by_segment`, `max_depth_m`, `padding_m`, the step limits,
`base_pose_source` (`log` or `assumed`), `unknown_joints` / `unset_joints` (joint-name mismatch between log and model), `notes`. This is the input
contract of `collision_score.py` (`count`, `events[]`, `checked_states`, `model`); the extra fields are additions.

## Limits

- This is the planning model, not the simulator. The URDF collision shapes can differ from the physics geometry of Gazebo (SDF) and MuJoCo (MJCF),
  and the padding is a choice. A pass here says the recorded motion is clear in the planner's geometry; it does not say the simulated bodies never touched.
- The audit is only as good as the recording: about 10 Hz measured joint states, linear in between. A motion faster than that between two states is
  interpolated, not measured. The Gazebo recorder stamps with the wall clock, so a real-time factor far from 1 skews the stage windows by the drift.
- The scene is the wall (or room, or cloud) file, not the sim world. Obstacles in the scene file (`obstacles`) and anything the sim adds are not modelled.
  `depth` is FCL's penetration estimate; it can read about 0 for a primitive-against-box pair (seen for the base link against a wall box), so the count and the pair are the result, not the depth.
- Base pose from the recorder is the TF `odom` to `base_footprint`; the wheels' z and the ground plane are not in the scene (no floor, unless the scene has one).
- The host has ROS Humble only. The checker was compiled with plain g++ against Humble's moveit_core and run on a synthetic joint log with the `generic_6dof` arm
  description (a wall at 0.45 m in front of the base: one `base_link <-> wall_0` event; the same log with the base 1 m back: none; a far wall: none). It was not built with colcon on Jazzy,
  the `ur10e` description (needs `ur_description`) was not used, and it has not been run on a real run directory or a real recording.
