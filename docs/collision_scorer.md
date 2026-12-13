# Collision scorer

A measured collision count for a wall run, so a pass cannot score 100 percent coverage while the arm hits something.
Code: `src/simulation/sim_mujoco/sim_mujoco/collision_score.py` (no ROS), CLI `scripts/collision_score.py`
(installed as `lib/sim_mujoco/collision_score.py`), tests `test/test_collision_score.py`.

## What counts

Allowed: the tool pad on the target surface (the room face named in the segment label, `room_east|north|west|south|ceiling`, else `--target-regex`, e.g. `^wall_0` for the single wall; with neither the target is unknown and the score is not verified) while the manager runs a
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

## Verified

`collisions.verified` is false, with `unverified_reasons`, when the count rests on something unchecked: no manager log
or no contact-stage segment (then nothing is allowed and all force above `--min-force-n` counts), a stage that names no
face and no `--target-regex`, an empty recording, or a recording clock that is only fitted and not trustworthy. The CLI
then exits 3 (`--allow-unverified` returns 0); `passed_overall` in the verify result needs `verified`. `unmeasured` lists
contact classes the inputs cannot see (`arm_links` without a MuJoCo contact summary or in Gazebo); it does not change
`verified`, so a consumer that needs arm contacts must check it is empty.

## Clock

The Gazebo joint log (`joint_track_log.py`) is stamped in wall seconds too, with a `.start.json` sidecar, so the offline audit (docs/collision_audit.md) can be verified for Gazebo runs. The logs are wall clock, the CSVs seconds from the first sample. In MuJoCo the recording seconds are wall seconds;
Gazebo's are sim seconds and the real-time factor is not 1 and not constant (a real run ran at about 0.2 to 0.3).
So, in order:

1. a per-sample `wall` column in `run.csv.contacts.csv` (the Gazebo recorder writes it): the clock is measured;
2. `run.csv.start.json` with `"clock": "wall"` (MuJoCo recorder): one shift, rate 1;
3. `"clock": "sim"` (Gazebo, and any sidecar without a clock key): a piecewise-linear map through the sidecar start and
   the `TOOL_CONTACT` / `UNEXPECTED_CONTACT` lines, which carry a sim `t=` and a wall stamp (recording time is the sim
   time minus the sim time of the first contact row). It needs at least 2 such lines; force samples after the last
   anchor are not judged and make the score unverified; the sidecar alone is not a clock;
4. nothing of the above: a fit to the stage windows (all tied shifts kept, worst case scored, verified only if there are
   at least 3 force bursts, the tied shifts span under 4 s, at least 90 percent of the force is inside the windows and
   that is 25 points above chance).

MuJoCo `TOOL_CONTACT` lines carry wall time themselves and are judged against the stage windows directly.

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
  (`<parent>_fixed_joint_lump__<child>_collision`, accumulating down a chain). The injection leaves the lumping as the description
  has it (preserving the fixed joint of a massless link such as `base_footprint` breaks the spawn: sdformat drops the model) and
  puts each sensor on the surviving link, naming the collision by that rule, computed from the URDF's fixed-joint tree
  (`link_contacts.lumped_collision`; the joints `gazebo_tags.xacro` preserves are respected). Log lines name the link a
  collision came from, not the lump root.
- The node checks at startup (every 5 s, up to 12 times) which injected sensor topics are missing from `gz topic -l` (a contact
  sensor advertises its topic when created; it publishes messages only in contact, so silence alone proves nothing), and logs
  `LINK_CONTACT_CHECK injected=N live=M silent_sensors=.. robot_prefix=ok|none_seen|mismatch:..`, again at shutdown. A robot_name
  that does not match the contact names (every pair would be dropped as two world bodies) is logged as an error.
- `collisions.json` has `verified` and `unverified_reasons`. A Gazebo zero is `verified: false` when the header is absent, the
  check line is missing or says unknown, a sensor never bound, the prefix mismatches, or `link_contacts_self_collide` is off
  ('robot self-contact not measured'). MuJoCo runs with the link scan are unaffected.
- `unmeasured` lists `arm_links` for a Gazebo run unless the link log is live (check line: live equals injected, no silent sensor, prefix ok) and
  self_collide is on; only then can a Gazebo run pass a gate that needs the arm links measured.
- Self contact: `link_contacts_self_collide` must stay **false** with this robot. A Gazebo run with it on crashed gz sim (ODE
  `aabbBound` assertion): the telescopic lift stages overlap by design (`UNEXPECTED_CONTACT t=0.000 lift_stage_2_link <->
  lift_base_link [self] depth=0.1476`), and model-level `self_collide` turns that into huge constraint forces. There is no pair
  filter, so the arg is documented as not usable here. Robot self contact is instead measured offline (next section); without that
  audit a Gazebo run is `verified: false` with the reason 'robot self-contact not measured'.

Not verified in a simulator: that the predicted lumped names are the ones sdformat gives for chains deeper than one fixed joint (the check line shows a miss), that `gz topic -l` lists a sensor
topic before its first message, and the cost of about 30 sensors at 100 Hz (they publish only in contact).

## Offline collision audit (`collision_audit.json`)

A geometric self and robot-against-scene check of the states the run visited (an audit tool writes it; the scorer only reads
it). Put it next to `run.csv`; `collision_score.py` picks it up and `score(..., audit=dict)` takes it parsed.

The audit counts as a measurement only when its own `verified` is true. An audit with `verified` false or missing (no stage windows,
the base assumed at the origin, ...) still adds its events, but its zero is not trusted: its `unverified_reasons` come back as
`collision audit not verified: ...` and `arm_links` stays unmeasured.

    {"model": "planning_scene_acm",     # what was checked against what (free text; the allowed-collision matrix used)
     "checked_states": 1200,            # number of robot states checked, must be > 0
     "count": 1,                        # number of events, must equal len(events)
     "events": [{"kind": "self",        # "self" (robot link against robot link) or "link_world"
                 "pair": "arm_forearm_link <-> lift_stage_2_link",   # or "a" and "b" instead of "pair"
                 "t": 1700000050.3,     # wall seconds, optional (gives the manager segment)
                 "depth_m": 0.002}]}    # optional

Effect: its events join the collision count (`source: collision_audit`, type from `kind`); with `checked_states > 0`, robot
self contact and the arm links count as measured: `arm_links` leaves `unmeasured` and the Gazebo reason 'robot self-contact not
measured' is dropped. Any other gap (a silent sensor, a prefix mismatch, an unknown clock) still makes the run unverified. An
audit with no checked states, or a count that differs from its events, is itself an unverified reason. The audit checks
planned or recorded states, not contact physics: it says the geometry never overlapped at those states, not that no touch
happened between them.

## Existing runs (read only, no sidecar, so the clock is fitted)

| run | count | verified | what |
|---|---|---|---|
| MuJoCo `ct5-ng-s02_out_keep` | 3 | no | two self contacts (`arm_forearm_link` against `lift_stage_2_link` and `tool_mount_link`), plus 74 N on the target with no contact stage in the log |
| MuJoCo `ct4-ng-s02_out` | 0 | no | clock fit ambiguous (8 s) |
| Gazebo `gazebo-ng-onewall7_out` | 0 | no | only 2 force bursts to fit; arm links not measured |

None of these outputs predates a recorder sidecar by design; reruns write it.
