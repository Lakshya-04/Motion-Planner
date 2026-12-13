#!/bin/bash
# The four walls and the ceiling of an enclosed room, end to end in the Gazebo sim (ROOM_PASS_CEILING=0: the four walls only, the
# stage-1 behaviour, no ceiling slab in the world). The
# Gazebo counterpart of run_multi_stand_pass.sh for a room instead of one wall; the manager is an action server
# (run_on_start:=false) and one `execute_coverage` goal (multi_stand) runs the whole room:
#   scenario_sync.room_gz gen        room.sdf (closed, loaded with the ceiling) / room_walls.sdf (no ceiling slab), room_scene.json,
#                                    plan/room_scene.json (every face `pad` m behind the physical face: the tcp plane)
#   coverage_planner room_plan_tool  ordered stands inside the room, per stand the faces and columns it covers, per-face account
#   scenario_sync.room_gz stand-scenes   one MoveIt scene cloud per stand (whole room in front of the faces, the stand's
#                                    contact patches at the tcp plane; the pad-depth convention of walls_scene.pcd)
#   sim_gazebo sim.launch.py world:=room_walls.sdf, robot spawned at the world origin (the room is centred there)
#   manager room mode (room_plan_path): per stand stow, drive (navigate_to_stand), scene load for that stand, columns of the
#                                    face(s) the stand works on (a corner stand works on two walls); verify_result.json
#   room_verify.py                   measured coverage per face from the recording, merged into verify_result.json
#   collision_score.py               when installed: the `collisions` block, merged the same way
# The arm, dock, settle and speed knobs are those of run_multi_stand_pass.sh (MULTI_STAND_*, see its header: SPEED, SWATH, OVERLAP,
# TOOL_YAW, TARGET, PRESS, STANDOFF, APPROACH_EXTRA, DOCK_ATTEMPTS, REACH_FRACTION, ARM_REACH, LIFT_STROKE, LIFT_COST_WEIGHT,
# DOCK_SEED, DOCK_IK_SEEDED, DOCK_IK_CONTINUITY (default true here, false in run_multi_stand_pass.sh: the Gazebo film run that worked used true; with false the
# dock picked a different IK branch for every column), RECOVERY_KEEPS_BRANCH, SETTLE_TIMEOUT, TCP_SETTLE, TCP_SETTLE_TOL, LAUNCH_ARGS,
# MANAGER_EXTRA, ARM_CONTROLLER is not supported here; GZ_POSITION_GAIN default 2.0, GZ_PASS_JOINT_LOG, GZ_PASS_STILLS).
# Room knobs:
#   ROOM_PASS_OUT=/tmp/room_pass     output directory
#   ROOM_PASS_ROOM=room.yaml         RoomSpec yaml (default: scenario_sync's examples/room_default.yaml: 4 x 3 m, 2.6 m high,
#                                    centre 0 0). The robot spawns at the world origin yaw 0, so the origin must be inside the
#                                    room, at least 0.6 m from every wall (gen exits 3 otherwise)
#   ROOM_PASS_REPO=<repo checkout>   the source tree with src/simulation/*/wall_world.py (needed by room.sdf generation unless
#                                    SCENARIO_SYNC_REPO is set); also makes scenario_sync importable when it is not installed
#   ROOM_PASS_CEILING=1              1 (default) = plan and work the ceiling too: the closed room.sdf is the world (the ceiling slab is a collision
#                                    face for the arm, the lift and the tool; the collision scorer counts any contact), the planner gets
#                                    --include-ceiling, every stand's scene has the ceiling; 0 = four walls, room_walls.sdf, as stage 1
#   ROOM_PASS_CEILING_GAP=0.7        the arm base (lift + 1.17 m) stays this far below the ceiling plane: the lift stroke is cut to it (default 1.5 m becomes
#                                    0.795 m in the default room). Third Gazebo run: strokes ended at lift 0.97 to 1.06 m with the shoulder link (origin 0.18 m above
#                                    the arm base), upper arm and forearm (elbow at z 2.48) against the scene's ceiling plane (2.57 m); 0.5 m was too little
#   ROOM_PASS_TRAVEL_TOL=0.3         after a stow the arm must be within this many rad (any joint) of the travel pose, else it is jogged there (manager travel_pose_tolerance_rad,
#                                    0 = off). Run 5: stands 1 to 3 'arrived' with the elbow at -1.59 instead of +1.4..1.55 and the tool at z 2.685, through the ceiling plane
#   ROOM_PASS_STAND_ABORT=4          after this many columns in a row that failed at one stand, give up the rest of the stand (reported as failed columns) and
#                                    go on to the next stand (manager stand_abort_after_failed_columns, 0 = try every column)
#   ROOM_PASS_JOG_MAX_RAD=5.0 / _JOG_SPEED=0.3   the recovery jog toward the stow pose may move a joint this far (rad) and this fast: a wrist that had turned
#                                    4.71 rad the other way made the 2.5 rad default refuse the jog (room run 4); the straight joint-space line is not collision checked
#   ROOM_PASS_MAX_STROKE=0.4         cut every column into strokes of at most this many metres, each with its own dock (manager room_max_stroke_m, 0 = whole
#                                    columns of 1.6 m: the arm's IK drifted along those, see docs/sim_gazebo.md); the single-wall passes use 0.3 m strokes
#   ROOM_PASS_PAD=0.065              the tcp plane lies this far behind the physical face (the tool tip ends 6.5 cm short of the tcp)
#   ROOM_PASS_Z_BAND="lo,hi"         wall height band to cover in m (default 0.6,<room height - 0.4>). The whole wall height does not plan with the default arm
#                                    (1.3 m reach, shoulder 1.17 m on a lift cut to stay under the ceiling); the second Gazebo run's stroke on a
#                                    band starting at 0.4 stopped at about z 0.54 (the tool mount against the scene, and arm_upper_arm_link against
#                                    lift_carriage_link at the lowest rows), so the lowest rows are not reached by this arm from a wall stand. Rows
#                                    outside the band are reported as not covered (verify_result.json coverage_of_full_face_percent), not hidden
#   ROOM_PASS_FOOTPRINT=0.55         base footprint radius for the stand planner: the generic base is a 0.9 x 0.6 m box (urdf generic_base.xacro), its
#                                    corner circle is 0.54 m. 0.35 put the base front edge on the wall face (first Gazebo run: every plan from there collided with the scene); ROOM_PASS_CLEARANCE=0.10 extra distance from every wall
#   ROOM_PASS_REQUIRED_PERCENT=99.9  planned coverage every face needs for the plan to count as complete. The first Gazebo run's plan had 99.68 to 99.76 % on
#                                    the walls (a sliver one 1 cm raster cell wide, at the 0.35 m footprint); lowering it is explicit, ALLOW_PARTIAL=1 is the blunt switch
#   ROOM_PASS_TIMEOUT=36000          wall-clock seconds the goal may run (the client, the recorder and the joint log follow it, +600 s). Measured in run 5: about 17 s of
#                                    non-stroke time per 0.4 m piece against 21 s of stroke at 0.02 m/s; the whole room is about 860 pieces: plan 864 pieces, 341 m of strokes: 17000 s of stroke at 0.02 m/s and about 14700 s of overhead if every piece works, so 6 h is not enough, see docs/sim_gazebo.md "Time budget"
#   ROOM_PASS_CORNERS=0              0 (default) = every stand faces its wall; 1 = corner stands (diagonal) serve the end columns of two walls. Room run 5: the stowed arm of a
#                                    diagonal corner stand reached into the corner (tcp 1.8 cm from the scene plane), every approach there failed; 0 gives 13 instead of 12 stands
#   ROOM_PASS_ALLOW_PARTIAL=1        run even when the plan does not cover every face (the accounts say which); default stops
#   ROOM_PASS_SCENE_STEP=0.01        grid step of the per-stand scene clouds and ROOM_PASS_OCTOMAP_RES=0.01 the octomap resolution
#                                    (the step must not exceed the resolution or the octomap has holes)
#   ROOM_PASS_MIN_COVERAGE=0.95      the measured coverage every face needs (room_verify.py); ROOM_PASS_MAX_COLLISIONS=0
#   ROOM_PASS_BAND=0.02        distance from the face plane within which a tool sample counts as working
# Needs a sourced ROS environment with sim_gazebo, stand_navigator, ft_conditioner, compliant_trajectory_controller,
# ft_bridge_hardware, coverage_planner (room_plan_tool), manipulation_manager, coverage_task_msgs, motion_planner_moveit and
# mobile_manipulator_moveit_config. Extra arguments go to `ros2 launch manipulation_manager`.
# Collision scoring: segment labels are room_<face>_column_<n>, which collision_score.py reads for the target face and the contact stage
# (its `verified` flag and stage windows come from manager.log, so the manager's segment lines must be in $OUT/manager.log; the recorder's
# run.csv.start.json gives the clock). link_contacts_self_collide:=true must NOT be passed: it crashes gz sim (the lift stages overlap by design).
# NOT run in a simulator by the author of this script (docs/sim_gazebo.md, "Room pass").
set -u
PKG=$(ros2 pkg prefix sim_gazebo)
SHARE=$PKG/share/sim_gazebo
DATA=$SHARE/test/data
. "$PKG/lib/sim_gazebo/gz_pass_common.sh"
DESC=$(ros2 pkg prefix mobile_manipulator_description)/share/mobile_manipulator_description
GZ_PROFILE=${STAND_PROFILE:-ur10e_telescopic}
PROFILE=$DESC/config/profiles/$GZ_PROFILE.yaml
PAD=${ROOM_PASS_PAD:-0.065}
CEILING=${ROOM_PASS_CEILING:-1}
WORLD_SDF=room.sdf; CEIL_PLAN=(--include-ceiling --ceiling-gap "${ROOM_PASS_CEILING_GAP:-0.7}"); CEIL_SCENE=(--ceiling)
if [ "$CEILING" = 0 ]; then WORLD_SDF=room_walls.sdf; CEIL_PLAN=(); CEIL_SCENE=(); fi
SCENE_STEP=${ROOM_PASS_SCENE_STEP:-0.01}
OCTO_RES=${ROOM_PASS_OCTOMAP_RES:-0.01}
TIMEOUT_S=${ROOM_PASS_TIMEOUT:-36000}   # the goal, the client and the recorder; room run 5 was cut by the old fixed 6800 s at stand 7 of 12

case "${MULTI_STAND_LAUNCH_ARGS:-}" in
  *link_contacts_self_collide:=true*) echo "run_room_pass.sh: link_contacts_self_collide:=true crashes gz sim (the lift stages overlap by design, an ODE aabb assertion); leave it at its default (false)"; exit 2 ;;
esac
[ "${MULTI_STAND_ARM_CONTROLLER:-jtac}" != jtac ] && { echo "run_room_pass.sh: MULTI_STAND_ARM_CONTROLLER=cartesian_tracking is not supported (jtac only)"; exit 2; }
export GZ_POSITION_GAIN=${GZ_POSITION_GAIN-2.0}
gz_init "${ROOM_PASS_OUT:-/tmp/room_pass}"
trap gz_stop_all EXIT

# 1. the room: worlds, scenes, the planner's padded scene
python3 -c "import scenario_sync" 2>/dev/null || {
  [ -n "${ROOM_PASS_REPO:-}" ] || { echo "scenario_sync is not importable: set ROOM_PASS_REPO to the source checkout"; exit 2; }
  export PYTHONPATH=$ROOM_PASS_REPO/src/common/scenario_sync${PYTHONPATH:+:$PYTHONPATH}
}
[ -n "${ROOM_PASS_REPO:-}" ] && export SCENARIO_SYNC_REPO=$ROOM_PASS_REPO
ROOM_ARGS=()
[ -n "${ROOM_PASS_ROOM:-}" ] && ROOM_ARGS=("$ROOM_PASS_ROOM")
ROOM_DIR=$OUT/room
python3 -m scenario_sync.room_gz gen "${ROOM_ARGS[@]}" "$ROOM_DIR" --pad "$PAD" > "$OUT/room_gen.log" 2>&1
RC=$?
[ $RC -eq 3 ] && { echo "the world origin (the robot's spawn) is not inside the room by 0.6 m: move the room's centre (see $OUT/room_gen.log)"; exit 2; }
[ $RC -ne 0 ] && { cat "$OUT/room_gen.log"; exit 2; }
[ -f "$ROOM_DIR/$WORLD_SDF" ] || { echo "no $WORLD_SDF generated: set ROOM_PASS_REPO to the source checkout (see $OUT/room_gen.log)"; exit 2; }
ROOM_H=$(python3 -c "import json,sys; print(json.load(open(sys.argv[1]))['room']['height'])" "$ROOM_DIR/room_manifest.json") || exit 2
Z_BAND=${ROOM_PASS_Z_BAND:-0.6,$(python3 -c "print(round($ROOM_H - 0.4, 3))")}
Z_LO=${Z_BAND%%,*}; Z_HI=${Z_BAND##*,}
# the band clip makes the plan's z range; the manager keeps the same limits
python3 - "$Z_LO" "$Z_HI" "$ROOM_H" <<'PY' || exit 2
import sys
lo, hi, h = (float(v) for v in sys.argv[1:4])
if not 0.0 <= lo < hi <= h:
    sys.exit(f'ROOM_PASS_Z_BAND {lo},{hi}: need 0 <= lo < hi <= room height {h}')
PY

# 2. the plan for the four walls and the ceiling: stands inside the room, columns per stand, per-face account
ros2 run coverage_planner room_plan_tool --scene "$ROOM_DIR/plan/room_scene.json" --out "$OUT/room_plan.json" \
  "${CEIL_PLAN[@]}" --start 0 0 --pad "$PAD" --z-band "$Z_LO" "$Z_HI" --arm-reach "${MULTI_STAND_ARM_REACH:-1.3}" --lift-max "${MULTI_STAND_LIFT_STROKE:-1.5}" \
  --mount-z 1.17 --footprint "${ROOM_PASS_FOOTPRINT:-0.55}" --clearance "${ROOM_PASS_CLEARANCE:-0.10}" \
  --required-percent "${ROOM_PASS_REQUIRED_PERCENT:-99.9}" \
  --swath "${MULTI_STAND_SWATH:-0.14}" --overlap "${MULTI_STAND_OVERLAP:-15.0}" --tool-yaw "${MULTI_STAND_TOOL_YAW:--90.0}" \
  $([ "${ROOM_PASS_CORNERS:-0}" = 0 ] && echo --no-corners) | tee "$OUT/room_plan.log"
PRC=${PIPESTATUS[0]}
if [ $PRC -ne 0 ] && [ "${ROOM_PASS_ALLOW_PARTIAL:-0}" != 1 ]; then
  echo "the room plan is not complete (exit $PRC, see $OUT/room_plan.log); ROOM_PASS_ALLOW_PARTIAL=1 runs it anyway"
  exit 2
fi
[ -s "$OUT/room_plan.json" ] || exit 2
ROOM_PLAN=$OUT/room_plan.json
# the lift stroke the plan used (cut below the ceiling when it has one): the manager's dock IK gets the same limit
LIFT_EFF=$(python3 -c "import json,sys; print(json.load(open(sys.argv[1]))['reach']['lift_max_m'])" "$ROOM_PLAN") || exit 2
# a rising piece lifts the lift about as far as the tool rises (room run 4: dock at lift 0.75 to 0.83, end of the piece at 1.10 to 1.16, arm against the
# ceiling plane and the lift carriage), so the dock may use only the lift stroke left after one piece: cap minus the piece length (not below 0.2 m)
LIFT_DOCK=$(python3 -c "import sys; print(max(0.2, round(float(sys.argv[1]) - float(sys.argv[2]), 3)))" "$LIFT_EFF" "${ROOM_PASS_MAX_STROKE:-0.4}") || exit 2
python3 -m scenario_sync.room_gz stand-scenes "${ROOM_ARGS[@]}" "$OUT/scenes" "$ROOM_PLAN" --pad "$PAD" --step "$SCENE_STEP" "${CEIL_SCENE[@]}" || exit 2
SCENE0=$OUT/scenes/scene_stand_0.pcd

summary_line() {
  echo "room knobs: sim=gazebo profile=$GZ_PROFILE room=${ROOM_PASS_ROOM:-default} pad=$PAD z_band=${Z_LO}..${Z_HI} corners=${ROOM_PASS_CORNERS:-0} ceiling=$CEILING" \
    "arm_reach=${MULTI_STAND_ARM_REACH:-1.3} lift_stroke=${MULTI_STAND_LIFT_STROKE:-1.5} swath=${MULTI_STAND_SWATH:-0.14} speed=${MULTI_STAND_SPEED:-0.01}" \
    "scene_step=$SCENE_STEP octomap_res=$OCTO_RES position_gain=${GZ_POSITION_GAIN:-0.1} out=$OUT"
}

# 3. the sim: the closed room (or, ROOM_PASS_CEILING=0, without its ceiling slab), the robot at the world origin (odom starts there)
# shellcheck disable=SC2046
eval gz_start sim_launch ros2 launch sim_gazebo sim.launch.py $(gz_sim_args) base_motion:=true \
  world:=$ROOM_DIR/$WORLD_SDF rviz_wall_scene:=$ROOM_DIR/room_scene.json rviz_plan_file:=$ROOM_PLAN ${MULTI_STAND_LAUNCH_ARGS:-}
gz_start stand_navigator ros2 run stand_navigator stand_navigator_node --ros-args -p base_profile:=$PROFILE

# 4. manager parameters: an action server, room mode, the scene per stand
cat > "$OUT/manager.yaml" <<YAML
manipulation_manager:
  ros__parameters:
    run_on_start: false
    frame_id: base_footprint
    world_frame: odom
    controller_name: combined_arm_lift_controller
    coverage_json_path: $ROOM_PLAN
    room_plan_path: $ROOM_PLAN
    verify_result_path: $OUT/verify_result.json
    wall_direction: [1.0, 0.0, 0.0]
    z_offset_m: 0.0
    coverage_z_step_m: 0.05
    coverage_z_min_m: $Z_LO
    coverage_z_max_m: $Z_HI
    coverage_eef_speed_mps: ${MULTI_STAND_SPEED:-0.01}
    dock_at_stroke_start: true
    stand_arrival_command: 'python3 -u $PKG/lib/sim_gazebo/wait_arm_settled.py --timeout ${MULTI_STAND_SETTLE_TIMEOUT:-90} >> $OUT/settle.log 2>&1; ros2 run motion_planner_moveit world_model_loader_node --ros-args -p point_cloud_path:=$OUT/scenes/scene_stand_{stand_id}.pcd -p frame_id:=odom -p octomap_resolution:=$OCTO_RES >> $OUT/world_model.log 2>&1'
    wall_clear_command: 'ros2 run motion_planner_moveit world_model_loader_node --ros-args -p clear:=true >> $OUT/world_model.log 2>&1'
    dock_attempts: ${MULTI_STAND_DOCK_ATTEMPTS:-6}
    tcp_settle_timeout_s: ${MULTI_STAND_TCP_SETTLE:-4.0}
    tcp_settle_tolerance_m: ${MULTI_STAND_TCP_SETTLE_TOL:-0.002}
    dock_seed_joint_state: ${MULTI_STAND_DOCK_SEED:-[0.1, 2.79, -2.80, -1.30, -2.20, -0.36, -1.5708]}
    dock_ik_seeded: ${MULTI_STAND_DOCK_IK_SEEDED:-false}
    dock_ik_continuity: ${MULTI_STAND_DOCK_IK_CONTINUITY:-true}
    room_max_stroke_m: ${ROOM_PASS_MAX_STROKE:-0.4}
    dock_ik_reach_fraction: ${MULTI_STAND_REACH_FRACTION:-0.0}
    dock_ik_reach_m: ${MULTI_STAND_ARM_REACH:-1.3}
    dock_ik_lift_joint: 0
    dock_ik_lift_min_m: 0.0
    dock_ik_lift_max_m: $LIFT_DOCK
    travel_pose_tolerance_rad: ${ROOM_PASS_TRAVEL_TOL:-0.3}
    stand_abort_after_failed_columns: ${ROOM_PASS_STAND_ABORT:-4}
    recovery_jog_max_rad: ${ROOM_PASS_JOG_MAX_RAD:-5.0}
    recovery_jog_speed: ${ROOM_PASS_JOG_SPEED:-0.3}
    dock_ik_lift_cost_weight: ${MULTI_STAND_LIFT_COST_WEIGHT:-2.0}
    recovery_keeps_branch: ${MULTI_STAND_RECOVERY_KEEPS_BRANCH:-false}
    dock_approach_extra_m: ${MULTI_STAND_APPROACH_EXTRA:-0.1}
    dock_standoff_m: ${MULTI_STAND_STANDOFF:-0.04}
    contact_y_overshoot_m: ${MULTI_STAND_PRESS:-0.005}
    target_force_n: ${MULTI_STAND_TARGET:-10.0}
    base_check: "off"
${MULTI_STAND_MANAGER_EXTRA:-}
YAML

# the tool point in the world frame, for room_verify.py (the wall json of the recorder is the single-wall score's, unused here)
python3 "$PKG/lib/sim_gazebo/record_run.py" --record "$REC" --timeout $((TIMEOUT_S + 600)) --frame odom --wall-x 0.0 \
  --wall-y 0.0 1.0 --wall-z 0.0 1.0 > "$OUT/record.log" 2>&1 &
REC_PID=$!
sleep 40   # gz, controllers and move_group up
gz_stills

# 5. the first scene (the stand arrival loads the stand's own from then on)
timeout 300 ros2 run motion_planner_moveit world_model_loader_node --ros-args \
  -p point_cloud_path:=$SCENE0 -p frame_id:=odom -p octomap_resolution:=$OCTO_RES > "$OUT/world_model.log" 2>&1
[ "${GZ_PASS_JOINT_LOG:-0}" = 1 ] && gz_start joint_track_log python3 "$PKG/lib/sim_gazebo/joint_track_log.py" --out "$OUT/joint_track.csv" --timeout $((TIMEOUT_S + 600))
gz_start manager ros2 launch manipulation_manager manipulation_manager.launch.py hardware:=jtac_mock profile:=ur10e_telescopic \
  use_sim_time:=true params_file:=$OUT/manager.yaml "$@"
sleep 10   # the manager's TF listener needs a few seconds of /tf before the goal
timeout $((TIMEOUT_S + 200)) python3 -u "$PKG/lib/sim_gazebo/execute_coverage_client.py" --multi-stand --coverage "$ROOM_PLAN" --timeout "$TIMEOUT_S" | tee "$OUT/client.log"
RC=${PIPESTATUS[0]}
echo "client exit code $RC (logs in $OUT)"
grep -E "room stand|stand [0-9]+:|arrived|not reached|contact success|dock failed|retract failed|stow|canceled|room mode" "$OUT/manager.log" | cut -c1-200
kill -INT "$REC_PID" 2>/dev/null; wait "$REC_PID" 2>/dev/null; REC_PID=
cat "$OUT/record.log"

# 6. coverage per face, measured from the recording, and the collisions
SC=0
if [ -f "$REC" ] && [ -f "$OUT/verify_result.json" ]; then
  python3 "$PKG/lib/sim_gazebo/room_verify.py" --plan "$ROOM_PLAN" --run "$REC" --verify "$OUT/verify_result.json" \
    --out "$OUT/room_coverage.json" --swath "${MULTI_STAND_SWATH:-0.14}" --band "${ROOM_PASS_BAND:-0.02}" \
    --min-coverage "${ROOM_PASS_MIN_COVERAGE:-0.95}"
  SC=$?
  echo "room coverage exit code $SC"
else
  echo "room coverage not measured: no recording or no verify_result.json in $OUT"
  SC=1
fi
CS_PY=$(ros2 pkg prefix sim_mujoco 2>/dev/null)/lib/sim_mujoco/collision_score.py
if [ -f "$CS_PY" ]; then
  python3 "$CS_PY" "$OUT" --max-collisions "${ROOM_PASS_MAX_COLLISIONS:-0}" --merge-verify
  CS=$?
  echo "collision score exit code $CS"
  [ $CS -ne 0 ] && [ $CS -ne 2 ] && [ $SC -eq 0 ] && SC=1
else
  echo "collision score skipped: collision_score.py is not installed; verify_result.json has no collisions block"
fi
summary_line
[ $RC -ne 0 ] && exit $RC
exit $SC
