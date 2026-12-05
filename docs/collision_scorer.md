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
| `tool_non_target` (tool against another wall, ceiling, obstacle) | MuJoCo and Gazebo `TOOL_CONTACT t=` lines; Gazebo `run.csv.contacts.csv` entity names when there are none |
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

Gazebo: the recorder's `run.csv.contacts.csv` has what the tool touches and the force. The Gazebo link-contact log adds the
rest (code `sim_gazebo/link_contacts.py`, node `scripts/link_contact_log.py`, on by default, `link_contact_log:=false` turns it off):

- gz-sim has no world-level contact topic; contacts come from `contact` sensors, one per collision. `sim.launch.py` injects one
  into the robot description for every `<collision>` of every link (base, lift stages, arm links, tool mount; update rate 100 Hz,
  published only while touching), bridges each to `/link_contacts/<link>`, and starts the node. The tool tip keeps its own sensor
  (`/tool_contact/contacts`), which the node also reads.
- The node prints one raw line per onset (new onset after 0.5 s without contact): `UNEXPECTED_CONTACT` for a link against a
  world body (`[link_world]`) or another robot link (`[self]`), `TOOL_CONTACT` for the tool tip against a world body, with depth
  and force, plus cumulative `*_SUMMARY` lines every 30 s and at shutdown. They go to the launch output, so they are in
  `sim_launch.log`, where the scorer reads them; no new file format. Both sensors of a pair report it, the log keeps one. A header
  line `LINK_CONTACT_LOG sensors=N self_collide=..` tells the scorer the log exists, so a run with no contact is a measured zero.
- When `TOOL_CONTACT` lines exist the scorer takes the tool's non-target partners from them and ignores the CSV `others` column.
- Designed contacts are ignored (`base_skid_link|ground`, `*wheel*|ground`).
- Robot link against robot link needs `link_contacts_self_collide:=true` (model `self_collide`); gz skips self contact otherwise, and
  DART never reports the two links of one joint. It is off by default because it changes the physics; the scorer notes it when off.

Silent-zero guards:

- Links joined by a fixed joint are lumped into their parent by the URDF to SDF conversion, which renames the collision
  (`<parent>_fixed_joint_lump__<child>_collision`), so a sensor naming the plain collision would never bind. The injection
  preserves the fixed joint of every link that has a collision (as `gazebo_tags.xacro` already does for the tool mount and
  the F/T sensor), so the names stay `<link>_collision`.
- The node checks at startup (every 5 s, up to 12 times) which injected sensor topics are missing from `gz topic -l` (a contact
  sensor advertises its topic when created; it publishes messages only in contact, so silence alone proves nothing), and logs
  `LINK_CONTACT_CHECK injected=N live=M silent_sensors=.. robot_prefix=ok|none_seen|mismatch:..`, again at shutdown. A robot_name
  that does not match the contact names (every pair would be dropped as two world bodies) is logged as an error.
- `collisions.json` has `verified` and `unverified_reasons`. A Gazebo zero is `verified: false` when the header is absent, the
  check line is missing or says unknown, a sensor never bound, the prefix mismatches, or `link_contacts_self_collide` is off
  ('robot self-contact not measured'). MuJoCo runs with the link scan are unaffected.
- Self contact: `link_contacts_self_collide:=true` (for a pass script: `MULTI_STAND_LAUNCH_ARGS='link_contacts_self_collide:=true'`)
  sets the model `self_collide`. It is off by default because it changes the physics and nobody has run the controllers with it;
  without it a Gazebo run is never `verified`. Room runs should turn it on once a sim run shows the controllers still work.

Not verified in a simulator: that the preserved fixed joints keep the sensors bound (the check line shows it), that
`self_collide` leaves the controllers working, that DART reports non-adjacent robot pairs, that `gz topic -l` lists a sensor
topic before its first message, and the cost of about 30 sensors at 100 Hz (they publish only in contact).

## Existing runs (read only)

| run | count | what |
|---|---|---|
| MuJoCo `ct5-ng-s02_out_keep` | 2 | self contact `arm_forearm_link <-> lift_stage_2_link` and `arm_forearm_link <-> tool_mount_link` |
| MuJoCo `ct4-ng-s02_out` | 0 | no contact lines; 100 percent of the force inside stage windows |
| Gazebo `gazebo-ng-onewall7_out` | 0 | tool only; arm links not measured |

`ct5-ng-s02_out_keep` has no contact force, so the stage windows are not fitted there. Those logs predate `TOOL_CONTACT`.
