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

## Verified

`collisions.verified` is false, with `unverified_reasons`, when the count rests on something unchecked: no manager log
or no contact-stage segment (then nothing is allowed and all force above `--min-force-n` counts), a stage that names no
face and no `--target-regex`, an empty recording, or a recording clock that is only fitted and not trustworthy. The CLI
then exits 3 (`--allow-unverified` returns 0); `passed_overall` in the verify result needs `verified`. `unmeasured` lists
contact classes the inputs cannot see (`arm_links` without a MuJoCo contact summary or in Gazebo); it does not change
`verified`, so a consumer that needs arm contacts must check it is empty.

## Clock

The logs are wall clock, the CSVs seconds from the first sample. In MuJoCo the recording seconds are wall seconds;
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

Gazebo: the recorder's `run.csv.contacts.csv` has what the tool touches and the force, so tool events are measured.
There is no contact log for arm links, lift or base, so those are not measured in Gazebo (the scorer says so in
`notes`). A cheap fix is a Gazebo contact sensor on every robot collision and a bridge to a recorder; not done here.

## Existing runs (read only, no sidecar, so the clock is fitted)

| run | count | verified | what |
|---|---|---|---|
| MuJoCo `ct5-ng-s02_out_keep` | 3 | no | two self contacts (`arm_forearm_link` against `lift_stage_2_link` and `tool_mount_link`), plus 74 N on the target with no contact stage in the log |
| MuJoCo `ct4-ng-s02_out` | 0 | no | clock fit ambiguous (8 s) |
| Gazebo `gazebo-ng-onewall7_out` | 0 | no | only 2 force bursts to fit; arm links not measured |

None of these outputs predates a recorder sidecar by design; reruns write it.
