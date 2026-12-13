#!/bin/bash
# Enclosed-room run in the MuJoCo sim: floor, 4 walls and ceiling, the robot spawned inside, the room in MoveIt's planning
# scene, the contact log scored per face (collision_score.py reads the face from the segment label, room_<face>; docs/sim_mujoco.md "Enclosed room"). Mirrors the Gazebo room pass; both read the same
# room spec (scenario_sync.room) and the room planner's stands.
#
#   ROOM_SPEC=room.yaml      scenario_sync room spec (default: its default room, 4.0 x 3.0 x 2.6 m, no floor face)
#   ROOM_SPAWN=x,y,yaw       where the robot starts, room frame, m and rad (default: the room centre, yaw 0). The sim, the
#                            planning scene, the scene the planner reads and the stands are all written in the frame of that
#                            start (odom), so the planner has to plan on $OUT/data/room_scene.json, not on the room-frame file
#   ROOM_STANDS=stands.json  the room planner's stands in the room frame, {"stands": [{"x":, "y":, "yaw":, "faces": [..]}]}
#                            (this format is what this script defines; planRoomCoverage has no serializer yet); written to
#                            $OUT/data/stands.json in odom
#   ROOM_STEP=0.02           spacing of room_walls.pcd, also the octomap resolution
#   ROOM_RUN_CMD='...'       the pass itself, run with bash -c after the sim and the planning scene are up, with ROOM_DATA
#                            ($OUT/data), ROOM_OUT, ROOM_STANDS_JSON and ROOM_SCENE_JSON in the environment. Its exit code is the
#                            pass's. Unset: an IDLE run (see below). The multi-face manager is not in this script (other work);
#                            run_multi_stand_pass.sh is the template for what the command has to start (planner, reachability,
#                            stand_navigator, manager, execute_coverage_client.py).
#   ROOM_IDLE_S=20           idle run: the robot sits at its spawn for this long, then the contact log is read. A pass of its
#                            own: it fails when the spawn pose or the room leaves the robot in contact with a face.
#   ROOM_MAX_COLLISIONS=0    collisions allowed by collision_score.py
#   MP_PROFILE=ur10e_telescopic   robot profile; ROOM_LAUNCH_ARGS more sim launch arguments; ROOM_OUT output (/tmp/room_pass)
# Needs a sourced ROS environment with sim_mujoco, scenario_sync, motion_planner_moveit, ft_conditioner and
# compliant_trajectory_controller installed. Exit: ROOM_RUN_CMD's (or 0 idle), 1 on a collision over the limit, 2 on bad input.
set -u
PKG=$(ros2 pkg prefix sim_mujoco)
SHARE=$PKG/share/sim_mujoco
LIB=$PKG/lib/sim_mujoco
OUT=${ROOM_OUT:-/tmp/room_pass}
MP_PROFILE=${MP_PROFILE:-ur10e_telescopic}
STEP=${ROOM_STEP:-0.02}
mkdir -p "$OUT"
ARGS=(--step "$STEP")
[ -n "${ROOM_SPEC:-}" ] && ARGS+=(--room "$ROOM_SPEC")
[ -n "${ROOM_SPAWN:-}" ] && ARGS+=("--spawn=$ROOM_SPAWN")
[ -n "${ROOM_STANDS:-}" ] && ARGS+=(--stands "$ROOM_STANDS")
eval "$(python3 "$LIB/make_scenario_scene.py" "${ARGS[@]}" "$SHARE/data" "$OUT/data" room)" || exit 2
echo "room $ROOM_NAME: faces $FACES, spawn (room frame) $SPAWN, $CLOUD_POINTS cloud points, $STANDS stands -> $OUT/data"
export ROOM_DATA=$OUT/data ROOM_OUT=$OUT ROOM_SCENE_JSON=$OUT/data/room_scene.json
[ -f "$OUT/data/stands.json" ] && export ROOM_STANDS_JSON=$OUT/data/stands.json

PIDS=()
start() { local name=$1; shift; setsid "$@" > "$OUT/$name.log" 2>&1 & PIDS+=($!); }
stop_all() {
  [ -n "${REC_PID:-}" ] && kill -INT "$REC_PID" 2>/dev/null && wait "$REC_PID" 2>/dev/null
  REC_PID=
  for p in "${PIDS[@]}"; do kill -INT -- "-$p" 2>/dev/null; done
  sleep 3
  for p in "${PIDS[@]}"; do kill -KILL -- "-$p" 2>/dev/null; done
  wait 2>/dev/null
  PIDS=()
}
trap stop_all EXIT

# the sim builds the room from room_scene.json (generate.py: room_world.py), robot at the origin of that frame
start sim_launch ros2 launch sim_mujoco sim_mujoco.launch.py profile:=$MP_PROFILE controller:=jtac conditioner:=true \
  payload_mass_kg:=0.5 move_group:=true base_motion:=true scene:=$ROOM_SCENE_JSON rviz:=false ${ROOM_LAUNCH_ARGS:-}
python3 "$LIB/record_run.py" --record "$OUT/run.csv" --timeout 3000 --frame odom > "$OUT/record.log" 2>&1 &
REC_PID=$!
sleep 25   # sim, controllers and move_group up

# all five (six with a floor face) faces into MoveIt's planning scene, in odom
timeout 180 ros2 run motion_planner_moveit world_model_loader_node --ros-args \
  -p point_cloud_path:=$OUT/data/room_walls.pcd -p frame_id:=odom -p octomap_resolution:=$STEP \
  > "$OUT/world_model.log" 2>&1 || echo "world_model_loader_node failed (see $OUT/world_model.log)" >&2

RC=0
if [ -n "${ROOM_RUN_CMD:-}" ]; then
  bash -c "$ROOM_RUN_CMD" 2>&1 | tee "$OUT/room_run.log"
  RC=${PIPESTATUS[0]}
  echo "room run command exit code $RC (logs in $OUT)"
else
  echo "idle run: ${ROOM_IDLE_S:-20} s at the spawn, no manager (ROOM_RUN_CMD is unset)"
  sleep "${ROOM_IDLE_S:-20}"
fi
stop_all
# the plugin writes its contact summaries (steps, depth, peak force per pair) when the sim shuts down, so score after it
echo "unexpected contacts (new pairs): $(grep -c 'UNEXPECTED_CONTACT t=' "$OUT/sim_launch.log" 2>/dev/null || true)"
grep -h "UNEXPECTED_CONTACT t=\|TOOL_CONTACT t=" "$OUT/sim_launch.log" 2>/dev/null | cut -c1-220 | head -20
python3 "$LIB/collision_score.py" "$OUT" --max-collisions "${ROOM_MAX_COLLISIONS:-0}" --merge-verify
CS=$?
echo "collision score exit code $CS (collisions.json in $OUT)"
[ $RC -ne 0 ] && exit $RC
exit $CS
