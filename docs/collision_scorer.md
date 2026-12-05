# Collision scorer

A measured collision count for a wall run, so a pass cannot score 100 percent coverage while the arm hits something.
Code: `src/simulation/sim_mujoco/sim_mujoco/collision_score.py` (no ROS), CLI `scripts/collision_score.py`
(installed as `lib/sim_mujoco/collision_score.py`), tests `test/test_collision_score.py`.

## What counts

Allowed: the tool pad on the target surface (name regex `--target-regex`, default `^wall_0`) while the manager runs a
contact-stage segment: `contact`, `press`, `connector`, `retract`, `unload` (`--stages`). The stage windows come from the
manager log (`segment_exec ... execution_ms=`); a retract or unload window is extended by `--exit-trail-s` (3 s) because
the pad leaves the wall after the manager's short execution time, windows closer than `--bridge-gap-s` (5 s) are one
window (planning gaps with the pad still pressed), and `--stage-margin-s` (1 s) pads each side.

A collision is anything else, one event per onset:

| type | source |
|---|---|
| `self`, `link_world` (arm link, lift, base, tool mount against a robot or scene body) | MuJoCo `UNEXPECTED_CONTACT t=` lines |
| `tool_non_target` (tool against another wall, ceiling, obstacle) | MuJoCo `TOOL_CONTACT t=` lines; Gazebo `run.csv.contacts.csv` entity names |
| `tool_target_outside_stage` (force above `--min-force-n`, 2 N, outside every window) | `run.csv` force column, or the Gazebo contacts CSV |

Each event has time, pair, segment (the manager segment it fell in, or `between_segments`), duration, depth and force
where the source has them. The output adds `by_link_pair`, `by_segment`, totals, the clock fit and `notes` (what was not
measured). The planner's `collision truncation` warnings are counted as `planner_truncation_warnings`, not as collisions:
they are predicted, not measured.

## Use

    collision_score.py RUN_DIR [--max-collisions 0] [--merge-verify] [--out FILE] [--json]

Reads `manager.log`, `sim_launch.log`, `run.csv`, `run.csv.contacts.csv` when present, writes `collisions.json`. Exit 0
within the limit, 1 over it, 2 with no input. `--merge-verify` adds `collisions` (`count`, `events`, `passed`, ...) to
`verify_result.json` and `passed_overall` (the old `passed` and the collisions); every existing field is unchanged.
Both multi-stand pass scripts run it after the score and fail the pass on a collision over
`MULTI_STAND_MAX_COLLISIONS` (default 0). The MuJoCo plugin writes its contact summaries when it shuts down, after the
pass script scored; run the CLI again on the output directory for the step counts and durations.

## Rooms: the allowed target follows the segment

With several surfaces (an enclosed room, `docs/sim_mujoco.md` "Enclosed room") the pad may touch only the face a segment works on.
`collision_score.py --room-pass room_pass.json` (found in `RUN_DIR` or `RUN_DIR/data`) reads the face names and builds one rule per
face: a segment label containing the face name as a word (`room_east_column_3_press`) or `patch_<id>` / `face_<id>` / `surface_<id>`
allows `^room_<face>(_\d+)?$`. `--target-rule LABEL_RE=TARGET_RE` adds rules in front. A label naming no face, or two, allows any face
of the room (the force-outside-stage check still applies). The MuJoCo `UNEXPECTED_CONTACT` pair now names the world geom
(`arm_forearm_link <-> world:room_ceiling`), so a link on the ceiling and on a wall are two events; links, lift and base against any
face are collisions in every segment. Tested on synthetic logs only (`test_collision_score.py`).

## Clock fit

The logs are wall clock, the CSVs seconds from the first sample. The scorer shifts the CSV so that most force samples
fall inside the stage windows and reports `alignment.inside_fraction`. The fit is made on the same windows it then
judges against, so a high fraction proves the windows are consistent with the force, not that nothing touched outside
them; a fraction under 0.8 adds a note.

## Simulator support and gaps

MuJoCo: the plugin logs `UNEXPECTED_CONTACT` (penetrating robot pairs), and, new, `TOOL_CONTACT t=` (the tool against a
world geom, again after a 50-scan break) and `TOOL_CONTACT_SUMMARY` (steps, depth, peak normal force).
Gaps: the link scan sees only penetrating pairs and logs one onset per pair for the whole run (a repeat is in the
duration, not a new event); with no stage windows (no manager log) tool-on-wall timing is not judged.

Gazebo: the recorder's `run.csv.contacts.csv` has what the tool touches and the force, so tool events are measured.
There is no contact log for arm links, lift or base, so those are not measured in Gazebo (the scorer says so in
`notes`). A cheap fix is a Gazebo contact sensor on every robot collision and a bridge to a recorder; not done here.

## Existing runs (read only)

| run | count | what |
|---|---|---|
| MuJoCo `ct5-ng-s02_out_keep` | 2 | self contact `arm_forearm_link <-> lift_stage_2_link` and `arm_forearm_link <-> tool_mount_link` |
| MuJoCo `ct4-ng-s02_out` | 0 | no contact lines; 100 percent of the force inside stage windows |
| Gazebo `gazebo-ng-onewall7_out` | 0 | tool only; arm links not measured |

`ct5-ng-s02_out_keep` has no contact force, so the stage windows are not fitted there. Those logs predate `TOOL_CONTACT`.
