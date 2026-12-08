# Current Tasks

This file is the active backlog. Completed historical software milestones are summarized first; remaining work follows in priority order.

## Final demo priority

- [x] Add the minimal manual launch, SSH controller and live mapping runbook.
- [ ] Complete the motor-disconnected Pi preview and supervised manual
  acceptance in the [manual demo runbook](../MANUAL_DEMO.md).

## Completed software milestones

- [x] PDR requirements captured
- [x] real/mock configuration separation and safety validation
- [x] Pi/Arduino protocol framing and mock MCU behavior
- [x] differential-drive kinematics
- [x] `MotorBridge` safety/fail-safe behavior
- [x] deterministic 2D world and LiDAR model
- [x] dynamic differential-drive simulator
- [x] simulated Arduino control path
- [x] dynamic `/odom`, `/scan`, and TF
- [x] RPLIDAR C1 dependency setup
- [x] live RPLIDAR C1 scan demonstration
- [x] SLAM Toolbox simulation integration
- [x] Nav2 simulation integration
- [x] repeated Nav2 goal execution
- [x] complex exploration world
- [x] pure frontier exploration algorithms
- [x] ROS autonomous explorer state machine
- [x] Nav2 path validation before exploration navigation
- [x] failed-frontier suppression
- [x] conservative exploration-completion detection
- [x] Foxglove visualization
- [x] 334 passing unit tests at documented software baseline
- [x] current project/agent documentation reconciled with implementation

## Next software task: benchmark exploration

Before changing the frontier policy:
- [x] log total exploration time
- [x] log simulated path length
- [x] count navigation goals
- [x] count failed goals
- [x] count suppressed/retried goals
- [x] record completion result
- [ ] compute or record accessible-area coverage where practical
- [x] exercise recorder on ROS 2 Jazzy/Pi (exploratory interrupted run)
- [ ] measure recorder/evaluator overhead
- [x] audit TF source/configuration and add opt-in controller diagnostics (TF_DIAGNOSTICS.md)
- [x] reproduce/diagnose Nav2 future extrapolation from stale map/odom timestamps (`tf-02`)
- [x] enable simulation-only `restamp_tf: true` as a single-variable experiment
- [x] validate restamping comparison on Pi (`tf-03`: COMPLETE 549.97 s, zero MPPI code 102)
- [ ] repeat before claiming general TF reliability; assess map integrity/coverage
- [x] add bounded opt-in simulator timer/watchdog instrumentation
- [ ] capture and diagnose control/watchdog timing and NOT_ARMED periods on Pi
- [ ] examine recorded maps around NO_VALID_PATH failures and large SLAM corrections
- [ ] add aligned offline truth-grid coverage analysis (see BENCHMARKING.md)
- [ ] save a baseline result for `build_complex_world()`

## Exploration tuning

After baseline metrics exist:
- [ ] reduce goal indecision/churn
- [ ] improve ranking/hysteresis
- [ ] reduce unnecessary waiting without destabilizing SLAM
- [ ] compare tuned metrics against baseline
- [ ] preserve sealed-room completion behavior
- [ ] preserve traversable-doorway behavior
- [ ] keep all tests passing

## Physical drivetrain integration

- [ ] confirm exact motor part number
- [x] confirm whether encoders exist
- [x] enter initial wheel diameter, track width, encoder signs, and provisional LiDAR mount
- [x] configure the measured axle-relative outline and 0.02 m padding
- [ ] confirm complete tire and caster sweep coverage before geometry approval
- [ ] confirm battery/regulator/Uno power arrangement
- [x] confirm MDD10A PWM/DIR wiring and common ground
- [ ] confirm hardware fuse/kill switch
- [x] choose wheel encoder odometry
- [ ] fill `config/robot.toml` with measured values
- [x] implement Arduino protocol-v1 firmware
- [ ] verify Uno PWM and direction on the bench across USB reset and watchdog expiry
- [x] implement additive encoder telemetry
- [x] verify raw encoder direction and count scale on `uno-1.1`
- [x] implement real serial `Transport`
- [x] implement the physical `/cmd_vel` bridge
- [ ] validate the physical `/cmd_vel` path on the Pi
- [ ] wheels-up watchdog/stop test
- [ ] low-speed controlled motor test

## Physical ROS integration

- [x] Ubuntu 24.04 ARM64 + ROS 2 Jazzy available on Pi
- [x] RPLIDAR C1 can publish live scans
- [ ] verify the published provisional `base_link -> laser` and physical forward alignment
- [x] implement the physical `odom -> base_link` publisher
- [x] verify initial encoder calibration, positive forward odometry, and `odom -> base_link` on the Pi
- [x] implement opt-in wheel feedback and a reusable supervised calibration batch
- [ ] verify loaded breakaway, sustained speed and stopping bounds in four
  directions with the feedback controller and the calibration runbook
- [ ] Approve a measured profile and demonstrate a proactive detour, bounded
  retreat and turn, and STOP/DISARM in both recorded rear-obstacle layouts.
- [ ] verify positive yaw on a hand-pushed counterclockwise turn
- [ ] refine radius with a measured straight roll and track width with a measured full turn
- [ ] verify sole TF ownership in the full physical SLAM graph
- [x] provisionally validate hand-pushed physical SLAM on the Pi
- [ ] record quantified return-pass map alignment
- [x] verify both raw motor polarities on the stand (+1/+1)
- [ ] validate controlled powered straight goal, obstacle avoidance, and STOP with live SLAM
- [ ] tune physical Nav2 footprint, limits, costmaps, and controller
- [x] wire physical collision monitor as the final velocity publisher
- [ ] validate collision monitoring on the rover
- [x] wire opt-in physical explorer preparation and confirmation of STOP on completion
- [ ] run and record first powered frontier exploration on the real robot

## Formal acceptance

The following remain unclaimed until the procedures in `test_procedures.md` are executed and recorded:
- [ ] T-AUTO autonomous operation
- [ ] T-NOMAP start with no preexisting map
- [ ] T-COV >= 90% accessible-floor coverage
- [ ] T-OBS stationary obstacle avoidance/clearance
- [ ] T-STOP automatic termination
- [ ] T-LOC localization/map quality
- [ ] T-BAT >= 30 minute runtime
- [ ] T-WD physical watchdog timing

## Project hygiene / decisions

- [ ] ratify proposed acceptance definitions (HQ-14)
- [ ] decide physical start command (HQ-16)
- [ ] choose final test environments (HQ-17)
- [ ] choose battery-runtime load profile (HQ-18)
- [ ] choose repository/ROS package license and consistent maintainer metadata (HQ-19)

3D Gaussian Splatting remains outside the committed project scope.

## sim-05 offline SLAM diagnosis

- [x] implement isolated replay filtering, measurements and A1/A2 reproduction gate (`SLAM_REPLAY.md`)
- [ ] validate harness on Pi/Jazzy; reproduce original map corruption in BOTH A runs
- [ ] only after gate passes, run B1/B2 with sole change do_loop_closing=false
- [ ] compare raw maps/TF and logs; adopt no SLAM change without reproducible evidence
- [ ] if A cannot reproduce, capture original-start graph/accepted-scan/constraint history live
