# Current Project State

Software baseline: `d0dce8b` (`Add autonomous frontier exploration`).

This document summarizes what the repository currently does and what remains for physical integration.

## Final physical demonstration

The manual launch defaults to collision protection. An explicit supervised
mode provides operator advisory warnings in a segregated demonstration area
with a spotter, while retaining scan/TF fail-safe stopping and V5 watchdogs.
Commissioning remains protected, and no faster profile was approved.

The V5 WASD profile remains the default. The Mac GUI can export
the original occupancy grid and metadata after acknowledged DISARM.
Faster manual limits and tighter directional stop bounds require
separate physical evidence. See the [manual speed validation guide](../MANUAL_SPEED_VALIDATION.md).

The final demo scope is manual operation and live SLAM. The dedicated
launch keeps the physical sensor, motor, and collision-safety chain.
The Mac GUI controls it over SSH. The [manual demo runbook](../MANUAL_DEMO.md)
documents deployment and the motor-disabled fallback. The Pi successfully drove with the Mac WASD GUI and published SLAM
to Foxglove. The current manual update uses only the validated maximum WASD
requests, preserves collision-checked zero commands during holds,
and separates the transport watchdog from movement-proof age.
The full-stack simulation passed. The update awaits a supervised
Pi retest.

## Low-resource physical launch after directional-03

The Pi replay reached its first frontier and confirmed STOP/DISARM
with zero contacts. The subsequent powered run cancelled FollowPath
when a periodic replan failed the initial whole-spin clearance
check. A later encoder gap caused a separate stale-recovery stop.
The candidate warms fixed directional geometry before autonomous
readiness and reuses valid paths. It still checks path validity,
keeps independent collision protection and preserves the approved V5
profile. See the [low-resource demonstration procedure](../PHYSICAL_DEPLOYMENT.md#low-resource-demonstration-after-directional-03).
Physical acceptance remains pending.

## Directional planner performance after directional-02

The prior directional candidate hit the 0.9 s search deadline in
four of six recorded startup benchmark requests on the 1.2 GHz Pi 4.
The planner now builds the same collision sweeps using row intervals,
reuses masks for identical collision data, and bounds exact-endpoint
search after it certifies a frontier viewpoint. See the
[Pi benchmark and incremental update](../PHYSICAL_DEPLOYMENT.md#directional-planner-performance-after-directional-02).

## Physical startup after directional-01

The Pi passed the suites at `3466962` but dispatched no goal. The
recorded startup scene reproduced nine rejected path requests. The
actual scan cleared the start turn, while the padded global costmap
cells triggered a rasterization conflict. The correction checks fresh
scan evidence and the complete known body sweep, permits a nearby safe
viewing pose, and bounds failed validation without preparing motion.
See [startup evidence and replay](../PHYSICAL_DEPLOYMENT.md#startup-correction-after-directional-01).
The corrected candidate still requires supervised hardware acceptance.

## Physical departure after recovery-01

The Pi confirmed three measured 0.15 m V5 retreats and the first
frontier. Subsequent arrivals at the same front-right corner repeatedly
triggered forward SlowZone. The 20% final command was below V5's minimum
sustaining translation speed. Nearby frontiers shared the approach.
The physical candidate now checks heading, directional monitor regions,
measured stopping volume and blocked departures during planning. It
retains the approved V5 profile and all stop/authorization checks.
See [the recorded returns and incremental trial](../PHYSICAL_DEPLOYMENT.md#directional-departure-validation-after-recovery-01).
The closed-loop Jazzy replay passed the reconstructed corner, mirror,
offset corner, doorway, corridor and trapped checks with zero contacts
and stationary termination. Two scan-built exploration scenes reached
COMPLETE at 100% and 97.35% ground-truth free-area coverage. The new
planner still needs a supervised Pi run.

## Simulation acceptance and physical candidate

Simulation runtime `40f4990` passed nine of ten held-out missions with
zero contacts in all ten. The physical integration ports axle frontiers,
alternate goals, and fresh-map completion. Powered exploration requires an
evidence-approved geometry profile. Encoder recovery retries once after
confirmed STOP in the existing deadline and requires fresh telemetry
and velocity before drive can resume. The Pi startup interruption from
experimental commit `12812d1` still needs an isolated supervised retest.
The candidate uses the measured axle-relative outline and offers
opt-in wheel-speed feedback. Prior loaded data exposed straight-line
overshoot and a one-wheel stall in all three 0.08 rad/s clockwise attempts.
The updated feedback controller, stopping envelope, and autonomous behavior
remain to be validated on the rover. The persistent calibration batch records
each authorized pulse and confirms STOP/DISARM before accepting its results.
The Pi built all five packages and passed 478 unit and 17 integration
tests at `19bc02d`. Its first 0.08 rad/s CW run exposed missed startup
assistance after the velocity smoother ramp. Pi testing of v2 passed
483 unit and 18 integration tests, then confirmed loaded clockwise
startup and ordinary-duty handoff. The subsequent CCW pulse stalled
the right wheel at +45 permille. The v3 candidate carries the proven
clockwise policy forward and adds bounded startup assistance for
CCW and low-speed straight commands. The Pi confirmed both v3 turns
at 0.08 rad/s. Forward at 0.010 m/s moved during startup and stalled
after the handoff. v4 holds zero below provisional operating points
of 0.025 m/s forward and 0.020 m/s reverse. The two low-turn receipts
still apply. The new translation points and speed-cap stops remain
to be checked under load.
The v4 autonomous run reached its first frontier in 27.4 s and
confirmed STOP/DISARM. On the next goal, the inside wheel stalled in a
forward curve despite healthy serial and lease telemetry. The v5
candidate limits translation curvature before Collision Monitor and
holds zero when a safety-reduced command is no longer feasible.
Both v5 mirrored loaded curves passed. The next physical autonomous
run reached its first frontier without a base fault and then held at
a forward slowdown. Its recovery was aborted before a reverse command.
The follow-up candidate adds bounded stationary sensor reacquisition,
one pre-motion reselection, distinct alternate-route validation and
a local-costmap sweep for changed arcs. Physical retesting is pending.
See [PHYSICAL_DEPLOYMENT.md](../PHYSICAL_DEPLOYMENT.md).

## Executive summary

The Raspberry Pi can run a complete autonomous simulation pipeline:

```text
dynamic robot simulation
 -> simulated LiDAR + odometry
 -> SLAM Toolbox
 -> Nav2
 -> custom frontier explorer
 -> autonomous NavigateToPose goals
```

The team reports successful USB-only watchdog testing and powered bench tests
with each motor individually and both motors turning in opposite directions
on firmware from `1711091`. The physical integration branch adds firmware
`uno-1.1` with atomic encoder snapshots, exclusive USB serial, encoder
odometry, and physical launch stages. The team verified the initial
motor-disabled physical bringup on the Pi. Uno `uno-1.1` reported capability
`03`, and the real C1 published Standard-mode scans around 10 Hz.
`/physical/encoders`, `/odom`, and `odom -> base_link` published correctly.
A hand-pushed forward roll produced positive odometry x and confirmed both
encoder signs. Serial diagnostics showed zero timeouts, bad frames, or NAKs,
and no MCU fault. `enable_motion` and motor enable were both false.

## Exercised on Raspberry Pi

- ROS 2 Jazzy package builds.
- Dynamic differential-drive simulation.
- Simulated Arduino safety/control path.
- Moving `/scan`.
- Dynamic `/odom`.
- Simulated TF chain.
- SLAM Toolbox online mapping.
- Nav2 planning/navigation.
- Consecutive Nav2 goals.
- Simulated obstacle avoidance.
- Custom frontier detection/ranking.
- Autonomous goal selection and path validation.
- Failed-goal suppression.
- Stable exploration-completion detection.
- Foxglove visualization.
- Live RPLIDAR C1 scans.
- 334 passing unit tests at the documented software baseline.

## Not yet verified on the final physical robot

- The end-to-end ROS command path through the MDD10A.
- Motor direction/duty calibration.
- Final chassis dimensions and footprint.
- Final LiDAR mounting transform.
- Positive odometry yaw on a physical counterclockwise turn, measured straight-line scale, and effective track width.
- Quantified physical SLAM return-pass alignment and powered mapping behavior.
- Full physical `map -> odom -> base_link -> laser` chain.
- Full autonomous hardware run.
- Formal 90% coverage acceptance test.
- Formal obstacle-clearance acceptance test.
- 30-minute battery runtime test.
- Formal automatic-stop acceptance test.

## Major components

### Pure Python core

`src/lidar_robot/`

Important modules:
- `protocol.py`
- `config.py`
- `kinematics.py`
- `bridge.py`
- `transport.py`
- `mock_mcu.py`
- `world.py`
- `mock_lidar.py`
- `simulator.py`
- `exploration.py`

### ROS 2 workspace

`ros2_ws/src/`

Important packages:
- `robot_base_bridge`
- `robot_mock`
- `robot_bringup`
- `robot_explorer`

### Configuration

- `config/robot.toml` — real hardware values; unknowns remain unset
- `config/robot.mock.toml` — simulation-only values
- `config/slam_toolbox_sim.yaml`
- `config/nav2_sim.yaml`

## Complex world

The current simulator uses `build_complex_world()`.

The 8 m x 6 m world contains:
1. a central obstacle
2. a sealed room whose interior should remain unknown but unreachable
3. a reachable room with a 0.8 m doorway
4. partial walls creating occluded but reachable regions
5. a freestanding wall

This environment is intentionally designed to catch bad exploration assumptions.

## Current exploration state

The explorer:
- reads `/map`
- finds/ranks reachable frontiers
- waits for candidate persistence
- validates with `ComputePathToPose`
- sends `NavigateToPose`
- waits for navigation result
- lets the map settle
- suppresses failed areas temporarily
- publishes completion when no persistent reachable frontier remains and known map area is stable

Known weakness: larger-world exploration can be slow and indecisive.

## Recommended next software task

Add objective benchmark logging before tuning:
- completion time
- path length
- number of goals
- failed goals
- suppressed/retried goals
- coverage
- final reachable unknown area

Then tune exploration and compare against the baseline.

## Physical integration priority

1. Confirm the LiDAR alignment, sensor coverage and complete caster envelope.
2. Compare feedback to the Pi's open-loop evidence with a supervised loaded batch.
3. Establish stopping bounds and complete STOP/watchdog checks before review and approval.
4. Run one authorized autonomous mission with a disconnect operator and recording.

Initial calibration uses a 0.045 m wheel radius, 0.3488 m wheel-center
track, and 8,400 counts per output turn with forward encoder signs +1
left and −1 right. The LiDAR mount is provisionally (0, 0, 0.127) m with
zero yaw. The existing `uno-1.1` image supports this configuration.
Manual physical SLAM is provisionally validated by the team. The C1 scan
stayed visible in the map frame, the map updated at about 0.500 Hz while
rolling, and odometry published at about 30.3 Hz. The team reported no
obvious TF or SLAM failure and clean Uno diagnostics. The controlled Nav2
configuration used a temporary 0.40 m square footprint with 0.02 m
padding, the Pololu #4756 nominal 76 RPM, and 0.08 m/s and 0.4 rad/s host
limits at that stage. The team has confirmed that positive duty drives each wheel forward,
so the tracked motor signs are +1/+1. The powered exploration launch
requires explicit opt-in and prepares each validated Nav2 goal. Completion
waits for an acknowledged STOP/DISARM. In the first powered trial the
rover started driving, stopped, then did not respond to Nav2 recovery.
The team also observed a 0.300 m inflation radius warning against the
0.311127 m circumscribed footprint. The follow-up keeps an active session
armed at zero duty during fresh zero commands and sets physical costmap
inflation to 0.35 m. Stale or invalid input and emergency STOP still
disarm. The physical rerun and obstacle avoidance remain unverified.

### Physical scan/TF startup investigation

In the next autonomous trial the rover stayed stationary. The Pi logs
showed an unconnected map chain, SLAM scan-filter drops, and costmap
out-the-back TF errors. One correlated log/scan pair was 0.399 s apart.
That is header-to-consumer age, which can include acquisition, transport,
queueing, and scheduling. It does not identify an offending TF edge or
establish CPU saturation.

Stationary encoder samples with advancing uptime already produce
`/odom` and `odom -> base_link` at the 33 ms poll cadence. Both share
the same host ROS timestamp per sample. Duplicate MCU uptime skips a sample, and a serial or odometry fault
inhibits publication. The physical
launch now starts Nav2's lifecycle only after usable scan-time local
TF and SLAM map/TF are present, and the explorer waits for Nav2 active
before planning or preparing. `/physical/timing` records exact stamp
relationships. Runtime and full-load timing comparison remain pending
on the Pi.

Physical SLAM and the C1 driver retain their existing timestamps and
parameters. SLAM Toolbox filters incoming scans in `odom` first.
`restamp_tf` only changes the timestamp of the outgoing `map -> odom`
broadcast; it cannot repair missing input TF history.

### Physical readiness false negatives after startup

In the following Pi run, SLAM connected the TF tree, Nav2 activated, and
the planner returned paths of 34–48 poses. The rover stayed disarmed
because the explorer rejected validated paths on transient unready
snapshots. At those snapshots the scan-time TF lookups still worked,
but local scan and odometry callbacks were about 1.2–1.5 s behind.
The readiness timer, its subscriptions, and the synchronous frontier
evaluation previously shared the explorer's single-threaded executor.

Powered physical runs now launch a separate readiness process. The
initial Nav2 lifecycle and TF checks stay strict. A validated goal waits
through a transient health drop and is retried when readiness returns.
After three seconds of observed unavailability it is released without
frontier suppression. If already prepared, the explorer confirms a
revocation before trying again. `/physical/frontier_timing` reports the
evaluation and per-stage runtimes for comparison on the next Pi run.
Movement and full-load performance of this revision remain unverified.

### Powered navigation load and scan-age stops

On the `5df02e0` Pi run the rover prepared, armed and moved under its
first frontier goal. Collision Monitor then rejected C1 samples about
0.357–0.483 s old against a 0.35 s gate. At the same time the 10 Hz
physical MPPI controller missed deadlines, with logged rates as low
as 1.8 Hz. A serial write timeout during recovery latched the base.
The logs do not prove that CPU scheduling caused that serial timeout.

The next physical configuration keeps the 10 Hz target and replaces
MPPI with Regulated Pure Pursuit and the local voxel layer with a
planar obstacle layer. Collision Monitor retains its geometric stop
checks with a finite 0.75 s scan-age limit. Host writes have a 150 ms
timeout and diagnostic timing. A latched physical-base fault now
terminates explorer attempts with a restart-required reason. Simulation,
SLAM, firmware, and the MCU deadlines stay at the prior settings.
The physical performance and obstacle-avoidance rerun is pending.

### Autonomous authorization through command gaps

In the `6b2b8b7` run, physical RPP had only a few observed missed 10 Hz
deadlines, Collision Monitor no longer repeatedly stopped on stale sources,
and serial showed no timeouts, bad frames, or NAKs. Peak write and request
times were 74 ms. The rover drove and then encountered FootprintApproach.
Telemetry showed it armed at zero duty before dropping to DISARMED without
an MCU fault or operator hold. The host had revoked the session after a
command gap while the same Nav2 action was still in recovery.

The explorer now renews a goal-scoped lease at 5 Hz with a two-second
steady-time expiry. The base holds zero duty through a command gap while
the lease stays valid. It disarms on expiry or a hard fault, and every
outer navigation result requires acknowledged STOP/DISARM before the next
goal. The controller, collision geometry, progress checker, and Uno
firmware are unchanged. This lease behavior still needs the powered Pi
rerun.

### Physical collision envelope verification

The `bb69133` run demonstrated extended powered exploration, multiple
successful frontier goals, recovery motion, and exploration completion.
The operator also reported obstacle contacts and manually moved the rover
away from objects. This is evidence of functional exploration, with
collision avoidance still unvalidated. Data after manual relocation under
a running autonomous stack is unsuitable for collision validation.

The `1be8650` run validated slowdown and stopping before contact, but
the static stop box also blocked escape from the same obstacle. The
physical profile now selects translation, turn, or stopped/fallback
envelopes from the incoming velocity. Forward and backward shapes
protect the direction of travel while allowing a straight retreat
from an obstacle on the opposite side outside the padded footprint.
Rotation uses a ±0.32 m stop envelope for the padded corner sweep.
FootprintApproach, RPP collision checking, and scan-age stopping remain
in the physical stack. The directional response still needs the
motor-disconnected Pi checks and powered rerun. The C1 scan plane is
about 0.127 m high; objects outside it remain a sensing limitation.

In the `19d5f45` run, HardStop and SlowZone repeatedly alternated, and
the operator reported further contact. The two-return threshold can
release when a narrow target yields only one usable return, while the
small translation envelopes leave little margin during a release.
The next trial uses one return for each directional zone, enlarged
envelopes, a 0.20 slowdown factor, and a 0.05 m/s physical forward cap.
The operator still needs to measure all four rigid extents. See the
[runbook](RUNBOOK.md#record-the-next-powered-obstacle-trial) for synchronized
scan and velocity recording.

On `2fa26ee`, the operator reported that the enlarged one-return zones
slowed and then stopped the rover before contact. Nav2 could not resume
progress. Spin timed out and Jazzy's stock BackUp aborted its internal
costmap check before sending reverse velocity. Powered physical
exploration now routes only the BackUp recovery to a local
`nav2_msgs/action/BackUp` server upstream of the existing smoother and
Collision Monitor. The initial retreat requests 0.15 m at 0.025 m/s
with a 15 s timeout and requires odometric progress. The supplied run
bag remains on the Pi at
`/home/robot/rover-runs/obstacle-20261203-041745/bag`. Actual reverse
recovery still needs Jazzy integration.

On `d75b2bf`, the operator confirmed that physical BackUp was selected.
Runs showed SlowZone and reverse no-progress aborts, intermittent TF or
invalid-source stops, and eventually a latched fault on a single missed
ENC reply. The new serial policy stops on the first quiet timeout, waits
for fresh feedback and velocity, and latches on a second miss or failed
safety checks. ENC timing diagnostics can distinguish slow transactions
from long intervals between poll callbacks. The run bag confirmed that both retreats requested −0.025 m/s and
received a continuous −0.005 m/s after the ramp, with the Uno reporting
−20‰ per motor and only two right-wheel counts per attempt. The later
TF/source stops occurred outside both retreats. The physical reverse
SlowZone now passes 80% of the requested speed in the existing reverse
envelope, initially targeting −0.020 m/s (about 80‰). This trial value
still requires loaded drivetrain validation. The forward ratio, HardStop, recovery request and TF configuration
carry over. The physical-only responsiveness profile now uses
BackUp-first recovery, a 3 s pose progress allowance, and 0.5 s explorer
evaluation and settle periods. The initial timing target is BackUp
within about 5 s of a genuine stationary stall under healthy conditions.
The powered `f8ef78e` report measured 3.065 s from HardStop to
BackUp start and 0.181 s from FollowPath failure to BackUp start.
The bag shows all five retreat attempts held by HardStop during
negative commands. Recorded in-zone returns were consistently at the
right-rear corner, approximately x −0.26 to −0.21 m and y −0.37 to
−0.35 m in `base_link`. The rover did not move, and the bag did not
record the monitor's exact transformed scan or polygon outputs.
The four complete Pi frontier evaluations took 0.994–1.862 s, of which
0.853–1.596 s was ranking. The physical evaluator now shares one
inflation and distance flood-fill per map evaluation. Collision
geometry and physical safety policies carry over pending a measured
rigid envelope and controlled repeat.

## Demo-only work

A local RF2O handheld-LiDAR workspace may exist under `~/handheld_lidar_demo`. It is not part of the production architecture unless explicitly adopted.

## Benchmark instrumentation

Opt-in explorer JSONL logging now records timing, sampled odometry distance,
action outcomes, suppression/retry events and completion. See `BENCHMARKING.md`.
Coverage alignment and formal completed baseline trials remain pending; no
exploration policy or physical validation status changed.

Branch verification: `./scripts/test.sh all` on macOS passed 341 unit tests;
all 5 ROS integration tests skipped because ROS packages are unavailable.
`git diff --check` passed. These results do not establish ROS runtime validity.

User-reported Pi verification: 341 unit tests and all 5 ROS integration tests
passed; `git diff --check` passed; `robot_explorer`, `robot_mock`, and
`robot_bringup` built with colcon. The first recorder run was interrupted after
594.079 s measured exploration time. See `BENCHMARK_DIAGNOSTIC_01.md` for the
observed navigation/TF failure and retry loop; this is exploratory evidence,
not a formal completed baseline. Recorder overhead remains unmeasured.

Controller TF diagnostics are now opt-in via `benchmark_tf_diagnostics`; see
`TF_DIAGNOSTICS.md` for source audit, hypotheses and a short Pi procedure.
Exact action fields, attempt IDs, TF probes, rosout errors, evaluator timing
and state transitions are recorded. Pi diagnostic runs captured the TF failure
mechanism; `tf-03` now provides the comparison validation below.

Diagnostic-extension checks on macOS: `./scripts/test.sh all` passed 348 unit
tests; all 6 ROS integration tests skipped (ROS unavailable). `git diff --check`
passed. The new ROS diagnostic wiring smoke test remains pending on Jazzy/Pi.


## Controlled simulation TF timestamp experiment

`tf-02` on `576cfcb` reproduced four terminal code-102 navigation aborts;
raw TF and controller logs establish future extrapolation because `map -> odom`
timestamps failed to advance quickly enough for execution-time lookups.
`config/slam_toolbox_sim.yaml` now explicitly sets `restamp_tf: true` as the only
runtime change. MPPI/costmap tolerances remain 0.3 s. See `TF_DIAGNOSTICS.md` for
the evidence, rationale and exact 600 s Pi comparison procedure.

`tf-03` on `dc0db51` completed in 549.97 s with no MPPI code-102 aborts or
MPPI goal-transform exceptions. The original map/odom future-extrapolation issue
is provisionally resolved in simulation by restamping. This does not resolve
other timing/control issues or establish physical validation. Exploration, TF ownership, speed limits and safety behavior are
unchanged.

Local checks for this configuration-only experiment: `./scripts/test.sh all`
passed 348 unit tests; 6 ROS integration tests skipped (ROS unavailable).
`git diff --check` passed. No new tests were added: there is no existing SLAM
YAML parameter-test fixture; effective parameter checks are in the Pi procedure.


## tf-03 remaining runtime concerns

The comparison produced 18.31 m sampled travel, 7 accepted navigation requests,
3 successes and 4 aborts: one action-server acknowledgement timeout (result code
0, status ABORTED) and three code-208 NO_VALID_PATH results. Collision-monitor
odom/base timing errors, simulated motor NOT_ARMED periods, planner failures,
local-navigation stalls and map quality remain unresolved. Large map/odom
corrections (up to 3.69 m translation) make coverage uncertain. COMPLETE obeyed
the existing suppression-expiry/stability gates; it is not formal coverage
acceptance. See `TF_DIAGNOSTICS.md` for the comparison evidence.

Opt-in simulator control diagnostics now capture actual timer intervals/durations,
command age, bridge/MCU state, deadlines/duties and event source timestamps in a
bounded 1 Hz topic. Default is disabled; watchdog/TTL/re-arm behavior is unchanged.
See `SIM_DIAGNOSTICS.md` for the next Pi capture including `/map` and commands.
Pi validation/overhead measurement of this extension remains pending.

Instrumentation checks on macOS: `./scripts/test.sh all` passed 357 unit tests;
7 ROS integration tests skipped because ROS/built packages are unavailable.
`git diff --check` passed. New tests cover timing windows, event bounds, deadline
observation before late-frame refresh, observer-error isolation, unchanged wire
responses and no automatic re-arm. The new simulator topic smoke test still
requires Jazzy/Pi. Local unit success is not runtime/physical acceptance.

## Offline SLAM replay experiment

The isolated sim-05 A1/A2 -> gated B1/B2 harness is implemented; see
`SLAM_REPLAY.md` for evidence, timestamp/TF ownership contracts and Pi commands.
It tests loop closure against the observed 1.52 m correction/raw-map corruption.
No live configuration or runtime behavior changed. Missing pre-bag pose-graph
history can prevent baseline reproduction; no B experiment is permitted then.
Mac checks cover pure filtering/geometry/gates; actual Pi/Jazzy replay remains
unverified. No loop-closure fix or formal map/coverage acceptance is claimed.

Replay harness local verification: `./scripts/test.sh all` passed 365 unit tests;
9 ROS integration tests skipped (ROS unavailable on Mac), including mixed-TF CDR
and MCAP preparation checks. Python compilation and `git diff --check` passed.
No replay trial has been performed locally.

## Physical integration verification

The original bench firmware `1711091` was exercised by the team. The updated
Uno sketch compiled for `arduino:avr:uno` using Arduino AVR Boards 1.8.8 with
native AVR GCC 14.4.0. It uses 6,744 bytes of flash and 592 bytes of static SRAM.

On macOS, `./scripts/test.sh all` passed 385 host unit tests. Ten ROS
integration tests skipped because Jazzy was unavailable, including the new
motor-disabled physical node test with a simulated UART. Separate physical
SLAM and Nav2 YAML parsed and passed configuration checks. `git diff --check`
passed.

See the [runbook](RUNBOOK.md#physical-robot-bringup-on-the-pi) for the raw probe,
reflash, measurement and acceptance steps. The team verified motor-disabled hardware bringup and provisionally validated
hand-pushed SLAM on the Pi. Powered ROS checks are pending.

### Axle reference and collision investigation

The operator confirmed that the C1 is centered above the driven axle,
with the chassis extending forward. Existing differential-drive
odometry references the axle midpoint as `base_link`; the provisional
zero horizontal laser transform is consistent with that convention.
The symmetric body polygon is provisional. Both physical costmaps
receive its configured footprint and padding. FootprintApproach
subscribes to the local published footprint, while the directional
HardStop and SlowZones still use independent fixed polygons. Frontier
clearance is a circular bound about the axle. A global grid path and
a reachable frontier alone cannot establish a feasible heading
transition for an asymmetric body.

The measured axle-relative outline, caster sweep, LiDAR coverage, and
loaded braking response are inputs to a revised swept envelope. Until
those arrive, the physical geometry and recovery/control policy are
unchanged. An opt-in host trace records acknowledged wire duty,
encoder feedback, freshness and session state without extra UART
traffic. The [runbook](RUNBOOK.md#audit-axle-referenced-geometry-and-record-a-contact-investigation)
defines the capture and staged acceptance procedure.

In the `frontier-optimized-01` capture on `64b0b64`, 51 BackUps and 50
Spins ended with the same stationary odometry pose. Upstream recovery
commands reached the smoother. The monitor stayed in HardStop, and
the bag had no final velocity messages inside the recovery intervals.
A single later invalid-source transition was a separate event. The
recorded directional polygons contained a persistent rear obstacle
in both reverse and spin. The reported physical contact cannot be
located in time or matched to a body point from the bag alone.
The four previous Pi evaluations took 0.994–1.862 s. The new run's
282 full evaluations measured 35.5 ms median and 87.4 ms p95, at a
500.0 ms median interval.

The physical recovery tree now permits one replan after a successful
motion recovery. A failed BackUp may be followed by one bounded Spin.
An unsuccessful physical goal with no measured axle displacement, or
stale odometry, enters `TRAPPED` after acknowledged STOP/DISARM and
ends autonomous goal dispatch. The synthetic axle-envelope framework
can evaluate bounded straight retreats and either signed turn, but
does not change live geometry or route motion before physical
measurement and validation.

An explicitly approved local profile supplies the axle-relative rectangle
to both costmaps, frontier clearance, and the physical recovery action.
The action and Collision Monitor use the same generated HardStop polygons,
which add the measured braking envelopes to the existing protection.
Recovery checks fresh scan and odom TF, projects the HardStop polygon
through each candidate maneuver, and tests the body through braking.
It can choose a shorter reverse and ranks feasible signed turns by
swept clearance. A stationary turn aborts
after three seconds. A progressing slowed turn has up to seven seconds
to reach the same 0.35 rad bound.

The gated Nav2 tree replans at 2 Hz without discarding live obstacle
observations on planner failure. The global costmap updates at 2 Hz and
NavFn plans in known space with 0.08 m goal tolerance. NavFn and RPP
remain configured. The ungated profile is the default. Physical geometry,
loaded braking, and autonomous deployment still require on-rover validation.
After a failed bounded recovery, the gated tree propagates the BackUp
result to the explorer. The explorer enters TRAPPED after acknowledged
STOP/DISARM even if navigation made progress before the obstruction.

The motor-free Jazzy planner comparison uses the same 5 cm costmap and
synthetic asymmetric footprint for both plugins. Over 10 action calls per
case, NavFn took 0.77 ms median in open space, 2.26 ms around the obstacle,
and 2.95 ms into the constrained bay. Smac State Lattice with the stock
0.5 m differential primitives took 5.45 ms in open space. It returned
`NO_VALID_PATH` on all detour and bay-heading requests, with respective
median action times of 49.73 and 38.92 ms. NavFn's bay result provides no
proof that the terminal heading is executable. The comparison measures
planner calls on an ARM64 Jazzy VM, with no controller execution. Reproduce
it in an isolated ROS domain using
`ROS_DOMAIN_ID=73 python3 scripts/compare_physical_planners.py`.
