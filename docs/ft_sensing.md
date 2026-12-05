# Force/torque sensing: from a raw sensor reading to the contact wrench

JTAC (the compliant trajectory controller) and the force layer work on one quantity: the wrench the
environment exerts on the tool, at the tool control point (`link_tcp` on the real robot description, `tcp_link` in the simulated mobile-manipulator description), in the tool axes
(`core_types::Wrench`; pressing along the tool's +Z gives `force_z` of about minus the target). A real
wrist sensor does not report that. It reports a wrench at its own origin, in its own axes, with the weight
of everything beyond it and an offset. The conversion is four steps, in this order.

| Step | What | Why it is needed |
|---|---|---|
| 1. sign | +1 / -1 for the sensor's measure direction | Sensors differ in whether they report the load on the tool side or the reaction on the robot side. Gazebo has a `measure_direction` setting for exactly this. |
| 2. bias | subtract the no-load offset | Zero drift, electronics, mounting stress. |
| 3. gravity | subtract the payload's weight for the sensor's orientation | The sensor feels the tool, the plate and the adapter. Pose-dependent leftover force means the mass, centre of gravity or frame is wrong. |
| 4. move | re-express at the tool origin, in the tool axes: `torque_T = R^T (torque_S - p x force_S)` | The tool point is offset from the sensor. A force at the tool tip produces a real torque at the sensor that is not there at the tip. |

`force_core/wrench_conditioning.hpp` implements the four steps (plain C++, no ROS):
`WrenchConditioner::condition(raw, R_world_sensor)`, with `moveWrench`, `gravityWrench` and the config
(sign, bias, payload, tool frame in the sensor frame, gravity).

**The lever-arm term matters.** Rotating a wrench into another frame is not the same as moving it. With
the tool 0.2 m beyond the sensor, 15 N of contact with a little friction reads as several newton-metres at
the sensor and none at the tool point; a rotate-only change of frame reports those as a tangential torque,
which is what the tool's tangential-torque abort watches. A test pins both: the conditioner recovers the
contact exactly, the rotate-only version does not.

## What JTAC does today

JTAC wraps the ros2_controllers admittance rule. Its `ft_sensor.frame.id`, `control.frame.id` and
`gravity_compensation` (`CoG.pos`, `CoG.force`) parameters exist, but reading the installed implementation:
the wrench is only **rotated** into the world and control frames, never moved with a lever arm, and the
admittance dynamics are evaluated at the sensor frame. So `ft_sensor.frame.id` has to be the frame the
wrench is already expressed at, which is why the real-robot config uses `link_tcp` and relies on the
UFACTORY controller, which reports the external force at the TCP with the payload already removed
(`CoG.force: 0.0` for that reason). A raw sensor (a simulator, or a different robot) needs the conditioner
in front of it.

## How it is solved elsewhere

- **Payload identification** from static poses by least squares, then compensation, is standard: see
  [Duan et al., Sensors 2022](https://www.ncbi.nlm.nih.gov/pmc/articles/PMC8777628/) (excitation poses,
  least squares for load, gravity and inertial terms). Robot vendors ship a routine for it; an
  [ABB note](https://industrialmonitordirect.com/blogs/knowledgebase/identifying-abb-force-sensor-mass-and-inertia-data)
  (third-party summary, check against ABB's own documents) says to include the adapter plate and fasteners
  in the identified assembly.
- **ROS 2:** the [admittance controller](https://control.ros.org/iron/doc/ros2_controllers/admittance_controller/doc/userdoc.html)
  has the sensor frame, gravity frame and CoG parameters; it rotates, it does not apply the lever arm.
- **Simulators:** a sensor in Gazebo reports the wrench at the sensor origin, and its `frame` option only
  changes the axes the numbers are expressed in, not the point of application
  ([gz-sim `WrenchMeasured`](https://gazebosim.org/api/sim/9/WrenchMeasured_8hh.html)). MuJoCo's force
  sensor is reported in its site frame; a [forum thread](https://github.com/google-deepmind/mujoco/discussions/2006)
  reports a sign that differed from the docs, so each backend measures its own sign in a test.

## `identifyPayload`: calibrating mass, centre of gravity and bias

`identifyPayload(samples, gravity, sign)` fits mass, centre of gravity (in the sensor frame) and the six
bias values from static, contact-free readings, each with the sensor's orientation at that moment (from
forward kinematics). It needs at least four poses in which gravity, seen in the sensor frame, points in clearly
different directions: the largest angle between any two poses must be at least 10 degrees (a planar sweep
about one axis is enough; the fit recovers it exactly). A set below that is rejected with a message, not
guessed. A negative fitted mass is rejected too: it means the sensor sign is wrong, so repeat with `sign = -1`. It returns the fit residual. Static only: inertial terms are ignored, so use it, and the
compensation, at low accelerations.

## In simulation

The simulation backends ([simulation.md](simulation.md)) publish what a real sensor would: a raw wrench in
the sensor's own frame, with the payload's weight, plus a ground-truth contact wrench at `tcp_link` for
evaluation. The same conditioner then runs on simulated and real data, and the ground truth checks it.

MuJoCo, measured ([sim_mujoco.md](sim_mujoco.md), `scripts/contact_test.py`): the chain raw sensor ->
`ft_conditioner` -> `ft_bridge_hardware` (sensor `ft_sensor_tcp`) -> JTAC. Calibrating with six free-space
wrist poses through `capture_pose` / `identify` recovers the tool's 0.5 kg to 0.2 % and a centre of gravity
within 1 mm; after that the conditioned wrench is 0.000 N in free space. Pressing the wall with a 10 N
target through the bridge's `~/target_wrench` held 10.13 N (ground truth, std 0.03 N); over the 10 s of
contact the conditioned wrench differed from the ground truth by at most 0.004 N and 0.001 N m (rms
0.001 N, 0.0005 N m). Those are the limits of a noise-free rigid simulation, not of a real sensor; they
confirm the sign, the TF-derived orientation and lever arm, and the payload term, not noise, drift or
tool flex. The steady force is `target + K * d` for a reference `d` past the surface (the admittance spring
pulls toward the reference), so references belong on the surface.

## The ROS node: `ft_conditioner`

`src/control/ft_conditioner` wraps the conditioner: `wrench_conditioner_node` takes a raw
`geometry_msgs/WrenchStamped` in the sensor's frame and publishes the contact wrench in the tool frame
(`output_topic`, frame `tool_frame`), ready for `ft_bridge_hardware` (point its `source_topic` or
`injection_topic` at it).

| Parameter | Default | |
|---|---|---|
| `input_topic`, `output_topic` | `wrench_raw`, `wrench_conditioned` | |
| `sensor_frame` | empty: the message's `frame_id` | |
| `tool_frame` | `tcp_link` | the output frame |
| `world_frame` | `base_footprint` | any frame whose z axis is up: gravity's direction |
| `tool_in_sensor_from_tf` | `true` | `false`: use `tool_in_sensor_xyz` / `_rpy` (a simulator with no TF frame for its sensor) |
| `sign` | `1.0` | `-1.0` for a sensor that reports the reaction on the robot side |
| `payload_mass_kg`, `payload_cog_xyz`, `bias` | 0 | what calibration finds |

The sensor's orientation (for the payload's weight) comes from TF at the message's stamp, falling back to the
newest transform if that stamp is not there yet, but only if that transform is at most `max_tf_age` seconds
(default 0.1) older than the wrench; a static transform never ages. Beyond that the wrench is dropped, so a
stalled TF publisher stops the output instead of leaving it compensating with a frozen orientation. The
sensor-to-tool offset is looked up once (the sensor is rigid on the tool). A wrench with no usable TF is
dropped and counted, with a throttled warning, never guessed. `max_tf_age: 0` turns the limit off.

**Calibrating.** With the arm still and nothing touching the tool, move to a pose and call
`~/capture_pose` (it averages the raw wrenches of the last 0.5 s, and refuses with a message if the input is stale, too short, or the arm is not still: force spread or orientation drift above `capture_max_spread_n` / `capture_max_rotation_rad`); repeat in at least four poses that point gravity in clearly different directions in the
sensor frame (rotate the wrist about at least two non-parallel axes); then `~/identify`. The node fits mass,
centre of gravity and bias, starts using them immediately, and returns a YAML snippet to keep in the
parameters. `~/clear_samples` starts over. A degenerate set of poses is rejected with a reason.

Gazebo's wrench is `/force_torque_sensor_broadcaster/wrench` (frame `ft_sensor_link`) and MuJoCo's is
`/sim_mujoco/ft_raw`; both are raw readings of the form environment wrench plus weight, so `sign` stays
`1.0`. Launch: `ros2 launch ft_conditioner ft_conditioner.launch.py input_topic:=... payload_mass_kg:=0.8`.

### Measured in Gazebo

The Gazebo backend runs this chain end to end (`ros2 launch sim_gazebo sim.launch.py controller:=jtac
ft_conditioner:=true`, test `contact_control_test.py`, [sim_gazebo.md](sim_gazebo.md)). Calibration with six
contact-free wrist poses recovers the tool's mass (0.8003 against 0.8000 kg) and centre of gravity to better than
0.1 mm, bias zero. Against the ground-truth contact wrench at the tcp, the conditioned wrench differs by a mean of 0.001 to
0.005 N in force (max 0.011 N) and 0.2 to 1 mNm in torque (max 3 mNm) in steady contact of about 108 N along the tool with 120 N of
friction and a contact torque near 11 Nm about the tcp, which is the case where a missing lever arm term would
show (it would be off by several Nm). In free space it is 0.000 N. The sim sensor is noise-free and has no bias,
so these are the errors of the model, not of a real sensor. JTAC reads the result as the sensor `ft_sensor_tcp`
with `ft_sensor.frame.id` and `control.frame.id` equal to `tcp_link` (no rotate-only mismatch). In Gazebo the bridge is
loaded as `ft_bridge_hardware/FtBridgeSimSystem`, because `gz_ros2_control` accepts no other hardware base class.
The admittance axis did not hold a 10 N contact there; the cause (a stiff simulated contact with
velocity-servo joints, or a controller-side limit) is not established, see [sim_gazebo.md](sim_gazebo.md). The
script gates the mean error (1 N, 0.2 Nm); the maxima are printed, not checked.

## The `contact_free` gate (library)

The bias tracker (`force_core::BiasTracker`) only learns while the caller says the tool is free of contact, and
nothing published that flag. `force_core::ContactFreeGate` (`contact_free_gate.hpp`) computes it from the force
FSM state and the conditioned force magnitude. It is plain C++ with caller-supplied time, so the `ft_conditioner`
node can call `update(state, |F|, now_s, commanded_motion)` once per wrench sample and publish the result; the node
is not changed yet.

| Rule | Behaviour |
|---|---|
| Free states | only `kIdle` and `kApproach` (before contact is confirmed). Every contact state, `kRetractSettle`, `kRetractFollow` and `kAborted` are never free |
| Settle | after entering a free state from a non-free one (for example when a retract completes) it stays not free for `min_settle_s` (default 1 s) |
| Hysteresis | becomes free after `debounce_ticks` (5) consecutive samples under `free_below_n` (0.5 N); loses it at once above `not_free_above_n` (1 N) |
| Fail safe | NaN or infinite force, backwards or non-finite time: not free. Optional `require_no_motion` makes commanded motion not free |

Tested by 13 host gtests against fabricated traces; not run in a simulator or with the real node, and the default
thresholds are untuned.

## Not done yet

- Reading the sensor-to-tool offset and the payload from the robot profile / URDF, so no parameter has to
  be set by hand.
- Inertial compensation (acceleration terms), a low-pass filter ahead of the controller, temperature drift,
  and checking a real sensor's sign and frame against this convention on hardware.

## Force limiter (library)

`force_core::ForceLimiter` (`force_limiter.hpp`, plain C++) turns a hard force limit into a bound on the tool's velocity
into the wall. In contact the force grows at `F' = k v`; requiring `F' <= alpha (F_max - F)` keeps `F <= F_max`
forward invariant (the force closes in on the limit exponentially and cannot cross it; above the limit the velocity is
forced to retreat). `limit(v_cmd, F)` returns `min(v_cmd, alpha (F_max - F) / k)`. The wall stiffness `k` is estimated while the tool is in
contact and moving (recursive least squares on `dF = k dx`, forgetting factor, clamped to `[k_min, k_max]`); before an
estimate exists it assumes `k_max`, the conservative choice. Before contact is felt the approach speed is capped at
`free_space_speed_mps` (the first contact builds about `k * speed * dt` of force per control step, so choose it from the
loop rate). Retreat velocities are never held back.

Limits: one axis (the wall normal), a linear spring model, no energy tank; it bounds the force the controller is told
to build and does not replace the tool's abort threshold or an e-stop.

### Normal-force regulation on cartesian_tracking_controller (opt-in)

The `arm_controller:=cartesian_tracking` path (a velocity-command controller, no admittance rule) pressed with 30 to
121 N on contact strokes because nothing measured the force. `diff_ik_core::NormalForceRegulator` (ROS-free, `normal_force_regulator_test.cpp`)
closes a force loop on the contact normal only; `cartesian_tracking_controller` wires it. Default off: `force.kp` and
`force.ki` are 0, no F/T sensor is needed and nothing changes.

Input conventions are JTAC's. The wrench comes from the `ft_sensor.name` semantic `ForceTorqueSensor` state interfaces, in tool
axes with +Z into the wall, and the pressing force is `F = -force.z + force.reading_offset_n`. The wanted force is
`force.target_n` until a `~/target_force_n` message (`std_msgs/Float64`, JTAC's topic name) arrives. If the F/T bridge already
subtracts its `target_wrench` upstream, the reading is the excess over the target: then set `force.target_n` to 0 (or send 0)
and let the bridge carry the target. The gate is `~/contact_phase` (`std_msgs/Bool`), which `trajectory_reference_bridge`
publishes from the manager's `admittance.selected_axes` and forwards `target_force_n` with; `force.gate_on_phase: false`
regulates always.

Per cycle: `F_f = lowpass(F, filter_tau)`, `e = target - F_f` minus `deadband_n` (zero inside it), `v = clamp(kp e + ki integral(e),
max_speed)`, `offset = clamp(integral(v), max_offset)`. The controller shifts the reference position by `offset` and adds `v` to the
reference twist, both along the measured contact normal (flange pose times tool offset times `force.normal_tool_axis`), so
the pose feedback and the feed-forward agree and the pose loop does not fight the correction. Below `contact_force_n`
the approach is capped at `free_space_speed`. With the gate off, a missing or non-finite wrench, or a hold, the PI state is
cleared and the offset decays at `release_speed`. Anti-windup: the integral freezes while the output or the offset is saturated.
Diagnostics gain `normal_force`, `force_speed` and `force_offset` (NaN while not regulating).

Choosing the gain: `kp` times the wall stiffness is a loop gain in 1/s and must stay well below the update rate and the
bandwidth of the velocity loop; 1e-4 m/s/N on a 20 kN/m wall is 2 1/s. Tested: the core (clamps, deadband, gate, release,
NaN, filter, integral action, a closed loop on a spring wall with a perfect position follower). Not tested: the controller
wiring (compiles in CI only), any simulator run, the real velocity loop and wall stiffness, hardware.

### Force limiter on JTAC (opt-in)

The controller parameter `max_integration_period_s` (default 0.015, 0 = off) caps the step that the admittance integrator and this limiter use in one cycle. The admittance rule is explicit Euler, so a cycle that overruns the 100 Hz budget would otherwise integrate with a long dt and can leave the stable range, which shows up as the "Cartesian offset diverged" reset. Joint rate limits still use the real period.

`force_limiter.enabled` (default false, needs `ft_sensor.name`) runs `force_core::NormalAxisLimiter` in
`JtacController::update()` after the Cartesian offset clamp, along the tool +Z (into the wall). Parameters
`force_limiter.{f_max_n, alpha_per_s, k_min_n_per_m, k_max_n_per_m, contact_force_n, free_space_speed_mps,
max_offset_m, windup_gain_n_per_m, retreat_speed_mps, reference_speed_cap_mps (0.1), reading_offset_n}`. Per cycle, with
`F = -force.z + reading_offset_n` (the conditioned wrench JTAC already reads):

1. offset cap: the commanded position is at most `reference + max_offset_m` into the wall;
2. force barrier: the command advances at most `alpha (F_max - F) / k` per second once in contact (before contact:
   the planned reference advance up to 0.1 m/s passes through, the compliance offset's own advance is held to
   `free_space_speed_mps`); the stiffness `k` is identified from the *commanded* position to the force, which is what
   the barrier acts through (for a soft position-controlled arm it is far below the wall's stiffness);
3. anti-windup: the offset beyond `max_offset_m` becomes a force `windup_gain_n_per_m * excess` subtracted from the
   pressing force the admittance rule sees, so its integrator stops growing while the output is clamped;
4. retreat: a reference leaving the wall faster than `retreat_speed_mps` while the offset points into the wall caps
   the offset at zero and resets the admittance state, so the release is immediate instead of the 2 s relaxation
   (`docs/sim_mujoco.md`, "Retreat").

The limiter acts only while the Z force axis is engaged (`admittance.selected_axes[2]`); otherwise it is reset and passes everything through, because an uncalibrated payload reads as a force in free space.

The correction is mapped to joints by damped least squares on the translational Jacobian. The F/T bridge's
`target_wrench` removes the target from the reading upstream: then `F` is the excess over the target, so set `f_max_n`
relative to the target (limit above target) and leave `reading_offset_n` at 0. A fixed `reading_offset_n` is wrong
while the bridge target is not yet published (it adds that offset in free space: the first MuJoCo attempt below).

Spring-wall tests at 100 Hz (`force_limiter_test.cpp`, `NormalAxisLimiter.*`; a position-controlled arm of 50 kN/m or
320 N/m servo stiffness, the ros2_controllers admittance rule, F_max 15 N, offset cap 5 cm against a 10 cm clamp
without the limiter; sensors: noise as stated), true peak force:

| case | without | with |
|---|---|---|
| step reference 15 cm into the wall, stiff arm | 488 N | 15.0 N |
| same, soft arm | 31 N | 15.0 N |
| ramp 5 cm/s through the wall, stiff / soft arm | 56 / 30 N | 15.2 / 15.0 N |
| ramp 5 cm/s, 0.6 N noise, 20 kN/m wall, stiff / soft arm | 58 / 31 N | 26.3 / 14.5 N |
| ramp 2 cm/s, same noise and wall, stiff arm | 23 N | 15.0 N |
| 10 N hold, steady force (stiff / soft arm) | 9.64 / 9.47 N | 9.64 / 9.52 N |
| retreat from 5 cm past (soft arm, 32 N target): peak, time to below 0.5 N | 40 N, not within 5 s | 15 N, 0.0 s |

What it does not solve: the first contact. A planned approach speed is passed through before contact, so the first
contact still adds about `k_eff * v * dt` on top of the limit (the 26.3 N row: 14 kN/m, 5 cm/s, 100 Hz is 7 N a
step, plus the arm's lag); only an approach at the limiter's own `free_space_speed_mps` stays within about 2.5 N of
`f_max_n` on a 20 kN/m wall. The loop rate sets the bound, as in #41. The simulated plant is a model: the sim arm and
the admittance rule differ from it in detail, and the windup release time without the limiter (not within 5 s here,
about 3 s measured) is not reproduced exactly.

MuJoCo contact check (`run_contact.sh`, 10 N target, 100 Hz, `f_max_n` 1.0 N relative to the bridge target so the absolute
limit is 11 N, `reading_offset_n` 0, limiter defaults otherwise). Three runs, the first two earlier failures of the
design that are fixed (the planned approach was throttled; a fixed reading offset stalled the arm in free space), and
one more that exposed the engaged-axis rule (the limiter acted on the uncompensated payload during calibration and
stalled the arm; it now acts only while `selected_axes[2]` is engaged). Final pair, from the recordings:

| | limiter off | limiter on |
|---|---|---|
| test verdict | passed | passed |
| steady force (middle half of the contact) | 10.11 N, sd 0.05 | 10.11 N, sd 0.05 |
| ground-truth peak | 12.27 N | 12.27 N |
| last sample above 0.5 N after the retreat | 0.3 s after the last above 5 N | 0.3 s after the last above 5 N |

The hold and the release are not harmed, and the limiter does nothing for the peak here: 12.27 N is 1.27 N above
the 11 N limit in both runs. Reason: the stiffness estimate is learned from the commanded position, which barely moves
in contact on this soft arm (about 300 N/m), so the estimate stays at the prior `k_max_n_per_m` (50 kN/m) and the
barrier's retreat speed `alpha (F_max - F) / k` is 0.5 mm/s, about 0.14 N/s. A run with `k_min_n_per_m` 200 and
`k_max_n_per_m` 1000 was planned and not made (run budget). The 100 Hz peak bound of #41 is therefore not solved in
the simulator by this stage with default stiffness bounds; the model tests above show the bound when the stiffness is
identified. In the recordings the release after retreat is the same with and without it, because the slow compliance
release is reset only when the reference moves back faster than `retreat_speed_mps`, and the test's retreat is a
joint-space trajectory (the end-of-trajectory release was already 0.3 s here with the force target off).
