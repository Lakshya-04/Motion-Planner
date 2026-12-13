# Coverage plan redundancy report

A coverage plan should not move for nothing: strips alternate direction (serpentine), no area is swept twice,
free-space travel between strips is one pitch, and the plan finishes at the bottom of the wall. The report in
`coverage_planner/core/plan_redundancy.hpp` measures this on an expanded plan (`expandCoveragePasses` output, or the
`final_lifted_and_expanded` object of `coverage_output.json`). It is ROS-free.

```bash
plan_redundancy_report coverage_output.json [--pitch 0.2] [--bottom-z 0] [--top-z 2] [--json-out report.json]
score_run --samples run.csv --wall wall.json --plan coverage_output.json   # adds "plan_redundancy" to the card
```

`plan_redundancy_report` prints a table, writes the JSON with `--json-out`, and exits 1 when it finds a jump, a
direction violation or a double sweep (2 = bad input).

| Field | Meaning |
|-------|---------|
| `strip_length_m`, `connector_length_m` | Cartesian passes summed; path between consecutive passes (connectors and jumps) |
| `jumps_over_2x_pitch`, `max_jump_m` | Connectors longer than 2x the strip pitch (pitch given, else the median connector) |
| `double_sweep_fraction` | Share of the touched cells (pitch/2 grid on the wall plane) crossed by two different strips. A tool's own there-and-back pass over one strip does not count. |
| `alternation_ok`, `direction_violations` | Single pass: consecutive strips must run in opposite directions. Double pass (`second_pass` tag present): every first pass must start at the same end |
| `final_end_z`, `ends_at_bottom`, `ends_at_top` | End of the last strip against the lowest and highest strip point (or `--bottom-z` / `--top-z`), tolerance pitch/2 |

The tests (`plan_redundancy_test`) lock the good behaviour: a single-pass serpentine of N strips (even and odd) has
no jumps, alternates, and for the first strip going up ends at the bottom for even N; a double pass has no jump above
the pitch, with and without strip connectors; the pre-#196 plan (full-length jump at every joint) is reported.

## Fix found by the report

With strip connectors on (`add_strip_connectors`) and a double-pass tool, the expander flipped the strip start but left
the planner's straight two-pose connector at the old end, so every joint cost two strip lengths. The expander now
re-aims such a connector from where the previous strip started to where the next one starts (connectors routed round
an obstacle, more than two poses, are kept).

## Strip and stand order

`checkTravelOrder` takes the stands in the executed order, each with its base position and its strips (columns) in
the executed order with their TCP start and end. Free-space travel is the TCP chord from one strip's end to the next
strip's start within a stand, plus the base distance between consecutive stands. It is compared with the best order:
per stand an exact search over strip order and direction (up to 8 strips, then nearest neighbour over all starts,
`exact=false`), and over the stand order (free start). The report gives executed, optimal and the excess in metres
and as a fraction.

Findings: the planner's column order (adjacent columns, alternating direction) has zero excess (tested for 1 to 3
stands); the stand order of `reachability` is already a nearest-next plus 2-opt tour, so no change was needed in the
planner. A shuffled order shows the excess in the tests, so a regression would be caught.

## Room coverage (walls and ceiling as one job)

`planRoomCoverage` (`coverage_planner/core/room_coverage.hpp`, ROS-free) takes the patches of an enclosed room, one `SurfacePatch` per face (for a rectangular room `makeFacetedWall` on a closed outline for the walls plus `makeCeilingPatch`), the tool profile, and the robot's reach and footprint (`RoomReach`). It returns the stands in visiting order, the columns each stand covers, the per-column plan from `planPatchCoverage`, and a coverage account per patch.

- **Room volume.** The bottom edges of the vertical patches form the outline in plan. A stand is allowed where a disc of footprint radius plus wall clearance is inside the outline and clear of every wall segment and every `RoomObstacle2D` box. `standAllowedInRoom` exposes the test; `checkRoomPlan` re-checks a finished plan (stands allowed, stands apart, every column corner within arm reach).
- **Reach model.** The tool point reaches a sphere of `arm_reach_m` around the shoulder; the lift moves the shoulder between `lift_min + arm_mount_offset_z` and `lift_max + arm_mount_offset_z`. A wall stand at distance `s` reaches columns within `sqrt(R^2 - (s - standoff)^2 - dz^2)` of its own position, with `dz` the worst height of the wall outside the shoulder range; a ceiling or floor stand reaches a disc of `sqrt(R^2 - dz^2)` at the tool height. A face the arm cannot reach is reported (`planned == false`, with a message) and never silently dropped.
- **Walls and corners.** Each wall is cut into disjoint column intervals, edges snapped to the raster resolution so a column belongs to exactly one stand. At a corner one stand placed at the same distance from both walls takes the end columns of both; the rest of each wall is cut between the corner intervals. The account counts cells in no column (gaps) and cells in the columns of more than one stand (double coverage); both are 0 by construction and tested.
- **Ceiling and floor.** The patch is tiled so each tile fits in the horizontal reach, each tile gets the allowed stand nearest its centre that reaches all four corners (a tile with none is split, then reported). A tile whose stand falls within `min_stand_separation_m` of a stand that also reaches it joins that stand instead of getting a second base pose.
- **Order.** Wall stands first (nearest neighbour from the start, then 2-opt), then the floor, then the ceiling stands.
- **Accounting.** The strokes (the cartesian segments) of every column are replayed on the full patch raster with `CoverageVerifier`; `covered_percent` is per patch, plus `min_covered_percent` for the room.

Success needs every patch planned, owned once and covered to `required_coverage_percent` (default 99.9). A sliver of a column (under half a cell) is absorbed by the neighbouring column, and a corner stand is used only at a convex corner.

Tested on a 4 x 3 m room with a 2.6 m ceiling and a 1.1 m arm on a 0 to 1.5 m lift (`room_coverage_test`): all five faces planned, every patch at least 99.9 percent covered by the planned strokes, every stand at least 0.45 m inside the walls, ceiling tiles within the stated reach, corner stands save wall stands, a pillar obstacle is avoided, an arm too short for the ceiling is reported. `planHorizontalStands` in the reachability core takes the same footprint check (`StandFootprint`) for a caller that uses the RM4D map instead of the parametric reach.

Not covered: obstacles on a patch (a window, a door), the base path and base collisions between stands, an arm base offset from the base centre, non-box obstacles, and any simulator or hardware run. The manager reads the result in room mode (see below, `docs/manager_parameters.md`).

### Room plan file (`room_plan_tool`)

`room_plan_tool` (`src/core/room_plan_main.cpp`, ROS-free, installed as `lib/coverage_planner/room_plan_tool`) reads a `room_scene.json` (`scenario_sync.room`, one wall entry per face with its `kind`), plans every face with `planRoomCoverage` and writes `room_plan.json`:

    room_plan_tool --scene room_scene.json --out room_plan.json [--include-ceiling] [--z-band LO HI] [--start X Y]
        [--arm-reach 1.3] [--lift-min 0] [--lift-max 1.5] [--mount-z 1.17] [--footprint 0.55] [--required-percent 99.9] [--clearance 0.10]
        [--stand-distance D] [--no-corners] [--ceiling-gap 0.5] [--swath 0.14] [--overlap 15] [--tool-yaw -90] [--resolution 0.01] [--pad 0.065]

Exit 0 when every face is planned and `checkRoomPlan` has nothing to report, 1 when the plan was written but is not complete (the accounts say which face), 2 for bad input. The ceiling and floor entries are dropped unless `--include-ceiling`. `--z-band` cuts the walls to a height band (the accounts are then relative to that band, and the file records it as `z_band_m`). `--pad` is how far the scene's planes lie behind the physical faces (the tool tip ends short of the tcp): the base keeps `pad` more distance from every wall. With the ceiling included, `--ceiling-gap` keeps the shoulder (lift + `--mount-z`) at least that far below the ceiling plane by cutting `lift-max` (default room: 1.5 m becomes 0.995 m); the room has one reach model, so the walls are planned with the cut lift as well. The ceiling's stands are the planner's own horizontal tiling (`planRoomCoverage`, footprint and clearance checked); `planHorizontalStands` of the reachability core (the RM4D-map version) is not called, it needs a built map. The default resolution is 0.01 m: at 0.02 a padded wall length that is not a multiple of the cell left one unowned cell column and the plan reported not complete (seen offline with 0.0125 too). The tool is a contact tool with the stated swath and overlap, vertical strokes and `--tool-yaw` as the tool frame yaw; no profile file is read.

File format `room_plan/1`: `frame_id`, `success`, `message`, `pad_depth_m`, `z_band_m`, `min_covered_percent`, `faces[]` (`patch_id`, `name`, `kind`, `normal` into the room, `origin`, `u`, `v`, `u_range_m`, `v_range_m`), `stands[]` in visiting order (`id`, `x`, `y`, `yaw`, `corner`, and `faces[]` with the `patch_id`, the `columns[]` extents and `coverage.path.poses` / `coverage.segments`, the layout of `final_lifted_and_expanded` in `coverage_output.json`, all columns of that face at that stand concatenated), `accounts[]` (per face `covered_percent`, `unowned_cells`, `multiply_owned_cells`, `stands`, `planned`, `message`), `check[]` (problems `checkRoomPlan` found), `reach`. Tests: `room_plan_io_test` (a 4 x 3 x 2.6 m room: faces load, the band clip, every wall at least 99.9 percent, poses on the face planes inside the band, every wall worked from some stand). On the default room with the stated arm (1.3 m reach, lift 0 to 1.5 m, shoulder 1.17 m above the lift zero, 0.35 m footprint, 0.1 m clearance, 6.5 cm pad) the four walls take 8 stands, 4 of them corner stands, every wall 100 percent of its raster; whether the real arm reaches what the parametric model says is not checked.

## Coverage feed over ROS

The manager can take its plan from the coverage planner over ROS instead of reading `coverage_output.json`. The default is unchanged: `coverage_source: json` reads the file named by `coverage_json_path` (or the goal's `coverage_json_path`).

| Parameter (`manipulation_manager_node`) | Default | Meaning |
|---|---|---|
| `coverage_source` | `json` | `json`: read the file. `ros`: use the latest `coverage_planner_msgs/CoveragePlan` on `coverage_plan_topic`. Any other value stops the node at start. |
| `coverage_plan_topic` | `/wall_coverage_service_node/coverage_plan` | Topic of the plan (`wall_coverage_service_node`'s `~/coverage_plan`). |
| `coverage_plan_timeout_s` | `10.0` | How long a task waits for a plan if none has arrived; then the task fails with "cannot load the coverage plan". |

Data flow with `coverage_source:=ros`:

1. `ros2 service call /wall_coverage_service_node/start std_srvs/srv/Trigger` makes `wall_coverage_service_node` call `GenerateCoveragePath`, lift and expand the result (`expandCoveragePasses`) and publish one `CoveragePlan` on `~/coverage_plan`. The publisher is now `reliable` + `transient_local` (depth 1), so the last plan is kept and a subscriber that starts later still gets it.
2. The manager subscribes with the same QoS at start and keeps the latest message. At the start of a task `RosCoverageSource` waits for it (spinning the node, up to `coverage_plan_timeout_s`), checks it (`success`, at least one pose, segment indices inside the path), and gives it to `buildCoverageIntents()`.
3. `buildCoverageIntents()` (`core/coverage_plan_intents.hpp`) is the code `CoverageOutputJsonSource` always had, moved out: columns by position along the wall, one stroke per segment span, resampling inside `coverage_z_min_m` to `coverage_z_max_m`, `z_offset_m`, `wall_direction`. Both sources call it, so the same plan gives the same `CoverageSegmentIntent` list (a gtest compares them).

Why the topic and not a service call: the planner side already has two entry points. `GenerateCoveragePath` takes an occupancy grid and returns the raw (not lifted) path, so using it from the manager would mean the manager rasterises the wall and repeats the lifting. `wall_coverage_service_node` already does all of that and already publishes the finished plan, so the only interface change is the QoS of that publisher (one line). It is the pattern ROS 2 gives for "latest value, available to late joiners" (the `transient_local` durability of the QoS guide; Nav2's `map_server` publishes `/map` the same way).

Notes and limits:

- With `ros`, a task uses the newest plan received. The goal's `coverage_json_path` is ignored. A new plan on the topic is picked up by the next task, not one that is running.
- The mission ledger identifies the plan by a text of its poses and segments (6 decimals) instead of the file bytes, so `resume` works the same way.
- The message frame is not checked: like the JSON, the poses are taken as given (`z_offset_m` converts base_link to base_footprint).
- Status: the conversion, validation and wait are host-tested (`coverage_plan_intents_test`). The ROS glue (`ros_coverage_source.cpp`, the node's parameters and subscription, the QoS change) was reviewed by hand only: it could not be compiled on the machine this was written on (Humble headers, Jazzy target), and no run on a simulator was done.

