# Supervised physical rover acceptance

For the finished manual mapping rover, use [FINAL_DEMO.md](FINAL_DEMO.md). This file records earlier physical integration and autonomy experiments.

Keep motor power disconnected through transfer, build, tests, and preview.
The checked-in TOML disables motors. The existing Uno firmware can stay
flashed if it reports `uno-1.1`, capability `03`.

## Recovery follow-up for the v5 hardware campaign

The recorded first frontier succeeded with zero base faults. At the
second frontier, sustained forward slowdown held the base at zero
electrical duty while Nav2 continued requesting motion. It then failed
its existing progress check. The bag contains no reverse command before
the 19 ms recovery abort. Odometry stayed stationary and the lease
remained live until the confirmed STOP/DISARM. The bag lacks scan and
TF, so the exact failed clearance condition and obstacle position
cannot be reconstructed.

The installed profile uses axle extents −0.06/+0.26 m, ±0.19 m laterally,
a 0.02 m margin, 0.10 m adopted translation stopping bounds, and
0.80 rad adopted stopping bounds in each turn direction. The recovery
and governed-curve costmap checks use that approved profile. They do
not substitute the smaller synthetic test fixture bounds.

### Behavior and diagnostics

- Recovery reports scan/TF stamps and categorized reasons on
  `/physical/recovery`. The scan, transformed returns, swept checks
  and measured motion progress use the same axle TF pose. Existing
  maximum scan and TF ages remain 300 ms and 150 ms. Lost sensor
  state can hold zero for up to 0.6 s per continuous outage within
  the original action limit. Movement waits for a fresh clearance
  snapshot and measured stationarity after the hold.
- Initial selection holds zero for at least 150 ms and requires a
  newer scan before the first move. An obstruction during this
  precheck allows one reselection, including a shorter 0.10 or 0.05 m
  retreat or signed turn if the envelopes permit it. A new obstruction
  after motion starts stops that maneuver. Reverse at 0.025 m/s remains
  feasible at the existing 80% reverse slowdown. A rotation whose
  sweep encounters the turn SlowZone is excluded because its
  0.08 rad/s ordinary-duty start is unverified.
- After a geometric rejection and confirmed STOP/DISARM, the explorer
  can spend up to 12 s validating an alternate frontier departure.
  A route sharing the failed first 0.30 m departure direction is
  suppressed. Sensor and authorization failures do not enter this
  alternate-path flow. A second blocked departure without sufficient
  translation, no alternative, or the deadline ends in TRAPPED.
- RPP checks its original arc. The governor now additionally checks
  a modified translating arc over two seconds on the fresh local
  costmap, including the padded footprint and bounded stopping
  translation and yaw. Lethal and unknown cells, a missing or stale
  grid, and invalid odometry hold zero. This may rule out tight curves
  even when a straight departure fits. The independent Collision
  Monitor still gates every command after the governor.
  `/physical/curve_guard` reports each change in check outcome.

### Verification

The Mac unit suite passed 499 tests. Ubuntu ARM64 Jazzy passed all
499 unit and 18 integration tests. The real Collision Monitor and
Navigator fixture also passed with the supplied Pi geometry profile.
An additional ROS smoke check with that profile verified that the curve
guard admits a clear arc, stops for lethal or unknown cells in the
stopping sweep, and returns to a clear arc after clearance is restored.

Two full axle-stress baseline missions used the accepted simulator
`40f4990`, drivetrain speed caps and simulated sensor timing.
They retained the simulator's own recovery adapter. The new physical
recovery and governor were exercised in the focused ROS tests.

| Mission | Independent coverage | Contacts | Wall error p95 | Outcome |
| --- | ---: | ---: | ---: | --- |
| Corner, seed 4 | 99.84% | 0 | 5.96 cm | Complete, stationary |
| Narrow corridor, seed 3 | 100% | 0 | 8.22 cm | Complete, stationary |

The first corridor launch stopped before recording a mission because
DDS had not resolved the simulated sensor publisher names. The rerun
passed the original publisher check. Logs, results and the recorded
command/odometry analysis are in the Mac `feedback-v5/recovery-review`
folder.

### Incremental Pi update

Stop the old launch and disconnect motor power. On the Mac:

```bash
cd ~/Documents/ee403w_physical_integration
git bundle create ~/ee403w-recovery-v5.bundle 46b6d55..codex/physical-robot-integration
scp ~/ee403w-recovery-v5.bundle robot@lidarbot.local:~/
```

On the Pi, preserve the local code edits before fast-forwarding. The
launch option below replaces the local 3-second decision-period edit,
and the committed diagnostic fixture includes the 5-second observation
window. Leave local TOMLs and the approved geometry file in place.

```bash
cd ~/ee403w_hardware_feedback
git status --short
git diff HEAD > "$HOME/ee403w-pi-before-recovery.patch"
git stash push -m "Pi local changes before v5 recovery update" -- \
  ros2_ws/src/robot_explorer/robot_explorer/explorer_node.py \
  ros2_ws/src/robot_bringup/launch/physical_explore.launch.py \
  tests/ros2_integration/test_tf_diagnostics.py
git bundle verify "$HOME/ee403w-recovery-v5.bundle"
git fetch "$HOME/ee403w-recovery-v5.bundle" refs/heads/codex/physical-robot-integration
git merge --ff-only FETCH_HEAD
```

The changes are Python source and use the existing v5 symlink install.
Keep any unrelated Pi edits separately. In each Pi terminal:

```bash
cd ~/ee403w_hardware_feedback
source /opt/ros/jazzy/setup.bash
source ros2_ws/install/setup.bash
export LIDAR_ROBOT_ROOT="$PWD" PYTHONPATH="$PWD/src${PYTHONPATH:+:$PYTHONPATH}"
export ROS_DOMAIN_ID=83 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
unset ROS_STATIC_PEERS
export RUN="$HOME/rover-runs/physical-feedback-05-recovery-01"
export EE403W_VALIDATED_GEOMETRY_FILE="$HOME/.config/ee403w/validated-geometry-v5.json"
mkdir -p "$RUN"
```

With power disconnected, run the normal suite and the installed-profile
variant of the real Collision Monitor/Navigator test:

```bash
git rev-parse HEAD | tee "$RUN/commit.txt"
./scripts/test.sh all
EE403W_RECOVERY_TEST_PROFILE="$EE403W_VALIDATED_GEOMETRY_FILE" \
  python3 -m unittest discover -s tests/ros2_integration -p test_physical_collision_monitor.py -v
```

### Consolidated supervised acceptance

Reuse the ten passing calibration receipts and the approved v5 profile
when the chassis, controller, surface and loading are unchanged. This
update adds holds and selection checks. It does not change wheel
feedback, its peak requests, the watchdog settings, firmware or the
adopted envelopes. Before powered operation, use a motor-disabled launch to check the
scan, odometry and local costmap:

```bash
EE403W_WHEEL_FEEDBACK=1 ros2 launch robot_bringup physical_explore.launch.py \
  config_path:="$HOME/.config/ee403w/robot-feedback-preview.toml" \
  enable_motion:=false autonomous:=false 2>&1 | tee "$RUN/preview.log"
```

Stop that launch before starting the powered stack. Start the lean
recorder in a separate Pi terminal:

```bash
ros2 bag record -o "$RUN/acceptance" --topics \
  /scan /tf /tf_static /odom /local_costmap/costmap /plan \
  /cmd_vel_nav /cmd_vel_smoothed_raw /cmd_vel_smoothed /cmd_vel \
  /collision_monitor_state /physical/recovery /physical/curve_guard \
  /physical/encoders /physical/base_fault /rosout
```

With explicit authorization and a second operator at the physical
disconnect, launch a short supervised mission with the Pi's observed
decision cadence:

```bash
EE403W_WHEEL_FEEDBACK=1 ros2 launch robot_bringup physical_explore.launch.py \
  config_path:="$HOME/.config/ee403w/robot-feedback-powered.toml" \
  enable_motion:=true manual_slam_validated:=true autonomous:=true \
  decision_period_s:=3.0 2>&1 | tee "$RUN/autonomous.log"
```

1. In a clear aisle, confirm ordinary exploration, a curved departure
   with local costmap clearance, and a completed frontier with DISARM.
2. In a supervised corner, use a visible soft obstacle to exercise
   forward slowdown. Leave space for one clear retreat and an alternate
   aisle. Require a stationary hold, then a fresh-snapshot reverse,
   shorter retreat or signed turn and a replan. If the selected sweep
   is blocked before motion, verify zero during reselection. Require the
   next goal to advance or complete.
3. With the rover already stopped, arrange a scene with blocked rear
   and turn envelopes and no alternate aisle. Verify TRAPPED and
   confirmed STOP/DISARM with no redispatch. Keep the operator outside
   the swept footprint throughout. Do not intentionally interrupt
   scanner or TF during powered operation.

For contact, unexpected motion or uncertainty, use STOP and the
independent physical disconnect. Keep the stationary tail in the bag.

```bash
ros2 service call /physical_base/stop std_srvs/srv/Trigger '{}'
```

## v5 curved-navigation candidate

The v4 diagnostic run reached the first frontier and revoked motion
with confirmed STOP/DISARM. At the second frontier it spun clockwise,
briefly slowed from −0.35 to −0.07 rad/s in the forward/turn SlowZone,
then commanded zero before entering the curve. The first translating
frame requested +0.035 m/s and −0.20 rad/s. The right wheel target
was about +0.00012 m/s and received zero duty. During the following
near-650 ms the right target was +0.00644 to +0.01285 m/s, with
+21 to +41 permille and essentially no measured motion. The left
wheel was moving at roughly 0.07 m/s. The 650 ms stall guard inhibited
the base with the lease still live and the serial path healthy.
The invalid-source report followed the fault by about 275 ms.

Earlier translating drive frames in the bag included 21 sampled wheels
with targets in the 0.020–0.025 m/s bin, all already rolling at the
encoder threshold. Together with the earlier straight operating points
this supports using 0.020 m/s as a provisional minimum translating
wheel target. It does not establish the minimum sustainable speed
under every caster direction, surface or load, or reliable breakaway
at exactly 0.020 m/s during a curve.

The feedback launch inserts a curvature governor between Nav2's
velocity smoother and Collision Monitor. It preserves linear speed
and only ages stamps, by up to 256 ns, to disambiguate the smoother's
repeated source stamps. For supported translating requests it limits
yaw magnitude so both target wheels keep the direction of travel and
a magnitude of at least 0.020 m/s. With the measured track, the
recorded +0.035 m/s, −0.164 rad/s request becomes +0.035 m/s,
approximately −0.086 rad/s. Its radius increases from about 0.21 m
to 0.41 m. RPP's own collision check still evaluates its original
arc. The independent HardStop and FootprintApproach evaluate the
governed command. Check path tracking and clearance in the first
supervised run, especially around tight inside corners.

Pure turns and the v4 forward/reverse straight operating points keep
their existing behavior. If Collision Monitor reduces the governed
command below a feasible wheel or body target, the base holds zero.
A subsequent fresh, feasible final command can restart through the
existing session and measured-direction checks. There is no traction
boost on curves or speed increase after Collision Monitor. Existing
stall, encoder freshness, watchdog, lease and STOP/DISARM protections
still apply. The existing pure-turn breakaway pulse is available only
when the final yaw matches the uniquely stamped pre-monitor yaw.
A slowed or unverified pure turn receives ordinary duty.

The 358 ms run-to-date polling maximum is present in a diagnostic
message at least 42.6 s before the stall while disarmed and with no
lease. The exact maximum interval is outside the recorded per-poll
samples. The maximum serial request at that point was 20 ms, with
zero timeouts. During the failed curve, acknowledged drive samples
showed 31–34 ms poll gaps and 7–11 ms ENC requests. Investigate a
repeated idle gap with a motor-disabled startup capture if needed.
This bag does not separate executor work from host scheduling before
motion. The 150 ms runtime deadline is unchanged.

### Install the incremental candidate

With motor power disconnected and the previous launch stopped, run on
the Mac:

```bash
cd ~/Documents/ee403w_physical_integration
git bundle create ~/ee403w-feedback-v5.bundle 79bed0c..codex/physical-robot-integration
scp ~/ee403w-feedback-v5.bundle robot@lidarbot.local:~/
```

On the Pi:

```bash
cd ~/ee403w_hardware_feedback
git status --short
git bundle verify "$HOME/ee403w-feedback-v5.bundle"
git fetch "$HOME/ee403w-feedback-v5.bundle" refs/heads/codex/physical-robot-integration
git merge --ff-only FETCH_HEAD
source /opt/ros/jazzy/setup.bash
(cd ros2_ws && colcon build --symlink-install --packages-select robot_base_bridge)
```

The new governor entry point requires the `robot_base_bridge` rebuild.
The existing `robot_bringup` symlink install picks up the Python launch
changes. In each new Pi terminal:

```bash
cd ~/ee403w_hardware_feedback
source /opt/ros/jazzy/setup.bash
source ros2_ws/install/setup.bash
export LIDAR_ROBOT_ROOT="$PWD" PYTHONPATH="$PWD/src${PYTHONPATH:+:$PYTHONPATH}"
export ROS_DOMAIN_ID=83 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
unset ROS_STATIC_PEERS EE403W_VALIDATED_GEOMETRY_FILE
export RUN="$HOME/rover-runs/physical-feedback-v5-01"
export V4_RUN="$HOME/rover-runs/physical-feedback-v4-01"
export V3_RUN="$HOME/rover-runs/physical-feedback-v3-01"
mkdir -p "$RUN"
```

With motor power disconnected:

```bash
python3 -c 'from lidar_robot.wheel_feedback import FEEDBACK_PROFILE; assert FEEDBACK_PROFILE == "wheel-feedback-v5"; print(FEEDBACK_PROFILE)'
ros2 pkg executables robot_base_bridge | grep -F physical_twist_governor
git rev-parse HEAD | tee "$RUN/commit.txt"
./scripts/test.sh all
```

### Two new mirrored curve pulses and profile review

With explicit authorization, a clear lane and the power-disconnect
operator ready, start supervised calibration:

```bash
EE403W_WHEEL_FEEDBACK=1 EE403W_PHYSICAL_MOTION_TRACE=1 \
  ros2 launch robot_bringup physical_nav.launch.py \
  config_path:="$HOME/.config/ee403w/robot-feedback-powered.toml" \
  enable_motion:=true manual_slam_validated:=true calibration_only:=true \
  2>&1 | tee "$RUN/calibration.log"
```

In the operator terminal, run the recorded curve and its mirror:

```bash
./scripts/calibrate_physical.sh batch "$RUN/pulses" --seconds 1 \
  --trial curve-right:forward:0.035:-0.164 \
  --trial curve-left:forward:0.035:0.164
```

Require both wheels to keep advancing, the measured turn to have the
correct sign, and STOP/DISARM to be confirmed. Record the unchanged
linear demand, reduced yaw before collision checking, actual speed
and residual yaw and distance after zero. If the inside wheel still
stalls, retain the bag and withhold profile approval. Check commanded
versus actual curvature and that the combined stopping sweep fits the
approved footprint and Collision Monitor envelopes.

Reuse the passing v4 pure-axis receipts and retained v3 low-speed
in-place turns from the same geometry and loading conditions. Use
the actual recorder run paths if they differ:

```bash
./scripts/calibrate_physical.sh draft "$RUN/validated-geometry-v5-draft.json" \
  "$RUN"/pulses/curve-*/result.json "$V4_RUN"/pulses/*/result.json \
  "$V3_RUN"/pulses/cw-low-*/result.json "$V3_RUN"/pulses/ccw-low-*/result.json
```

The draft includes the curved stopping distance in the forward bound
and the stopping yaw in the corresponding turn bound. Review the
combined sweep, existing geometry and safety evidence. Keep approval
false until all checks pass. An approved v4 profile cannot launch
powered v5 exploration.

After explicit v5 approval, install the reviewed profile as
`~/.config/ee403w/validated-geometry-v5.json` and preserve the v4 file
for rollback. Make the first run short and supervised.

```bash
export EE403W_VALIDATED_GEOMETRY_FILE="$HOME/.config/ee403w/validated-geometry-v5.json"
EE403W_WHEEL_FEEDBACK=1 EE403W_PHYSICAL_MOTION_TRACE=1 \
  ros2 launch robot_bringup physical_explore.launch.py \
  config_path:="$HOME/.config/ee403w/robot-feedback-powered.toml" \
  enable_motion:=true manual_slam_validated:=true autonomous:=true \
  2>&1 | tee "$RUN/autonomous-transition.log"
```

Start
with the heading offset from the clear aisle so the first goal needs
an in-place turn followed by an arc. For one bounded slowdown check,
use a visible soft obstacle from outside the swept path with the
disconnect operator ready. Observe zero electrical output for
infeasible forward slowdown, then paired motion on a fresh feasible
command after clearance returns. If the controller replans or recovers
instead, verify the recorded safe stop. Stop on contact, persistent
one-wheel motion, unexpected yaw, or unconfirmed DISARM. Keep the base STOP service ready:

```bash
ros2 service call /physical_base/stop std_srvs/srv/Trigger '{}'
```

Record the chain during that run:

```bash
ros2 bag record -o "$RUN/curve-transition" --topics \
  /cmd_vel_nav /cmd_vel_smoothed_raw /cmd_vel_smoothed /cmd_vel \
  /collision_monitor_state /physical/motion_trace /physical/encoders \
  /physical/base_fault /odom /scan /tf /tf_static /rosout
```

## v4 minimum operating points and final loaded checks

The failed v3 forward pulse kept requesting +0.010 m/s at every velocity
stage until the physical-base fault. Relative to the first upstream
command, the +60/+60 permille ACK at 115 ms moved both wheels. Their
speed reached 0.01578 m/s at 231 ms. The controller handed off to
+19/+20 permille at 242 ms as proportional feedback reduced the
overspeed. Both wheels stopped near 328 ms. The +31/+32 permille
ordinary duty at 371 ms failed to restart them. The net raw count
change was +56/−57, about 1.9 mm of forward travel. The stall fault
was recorded at 923 ms. Collision Monitor reported an invalid source
about 282 ms later. This trial measures the insufficient duty and
handoff response under load. It does not independently separate
breakaway friction, rolling resistance, caster effects or a lower
possible sustained-speed bound.

Normal Regulated Pure Pursuit uses a 0.035 m/s regulated and approach
minimum and a 0.05 m/s desired speed. Neither requires a 0.010 m/s
loaded crawl. The independent 20% forward slowdown still sends
0.007–0.010 m/s, and FootprintApproach or the smoother can also
reduce velocity. v4 holds zero for nonzero translation below
0.025 m/s forward or 0.020 m/s reverse. These are provisional operating
points based on previously demonstrated loaded speeds. The stop
suppresses the accompanying angular command as well. Forward SlowZone
therefore becomes a stationary hold at the motors while its published
velocity remains safety-reduced. The navigation progress checker can
abort a blocked path and request bounded recovery. Some tight layouts
may be impassable without a reliable crawl. Reverse BackUp at −0.025
m/s still admits the 80% slowdown to −0.020 m/s. A further reduction
stops the base and can produce a safe recovery abort.

Pure in-place turn control is unchanged. The two existing passing v3
0.08 rad/s turn receipts are valid for that operating point. Reuse
them with their original bags and profile names. Earlier open-loop
translation receipts support the selected operating points, but do
not supply v4 loaded stopping evidence. Existing geometry, LiDAR,
and watchdog evidence can carry forward where configuration and
conditions are unchanged. The new profile still requires review
and explicit approval.

### Install the incremental candidate

With motor power disconnected and the old launch stopped, run on the Mac:

```bash
cd ~/Documents/ee403w_physical_integration
git bundle create ~/ee403w-feedback-v4.bundle 82490da..codex/physical-robot-integration
scp ~/ee403w-feedback-v4.bundle robot@lidarbot.local:~/
```

On the Pi:

```bash
cd ~/ee403w_hardware_feedback
git status --short
git bundle verify "$HOME/ee403w-feedback-v4.bundle"
git fetch "$HOME/ee403w-feedback-v4.bundle" refs/heads/codex/physical-robot-integration
git merge --ff-only FETCH_HEAD
```

Use the existing local TOMLs and symlink install. In each Pi terminal:

```bash
cd ~/ee403w_hardware_feedback
source /opt/ros/jazzy/setup.bash
source ros2_ws/install/setup.bash
export LIDAR_ROBOT_ROOT="$PWD" PYTHONPATH="$PWD/src${PYTHONPATH:+:$PYTHONPATH}"
export ROS_DOMAIN_ID=83 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
unset ROS_STATIC_PEERS EE403W_VALIDATED_GEOMETRY_FILE
export RUN="$HOME/rover-runs/physical-feedback-v4-01"
export V3_RUN="$HOME/rover-runs/physical-feedback-v3-01"
mkdir -p "$RUN"
```

With motor power disconnected, confirm the version and run the tests:

```bash
python3 -c 'from lidar_robot.wheel_feedback import FEEDBACK_PROFILE; assert FEEDBACK_PROFILE == "wheel-feedback-v4"; print(FEEDBACK_PROFILE)'
git rev-parse HEAD | tee "$RUN/commit.txt"
./scripts/test.sh all
```

### Six new pulses, with the prior turn receipts

With explicit authorization, a clear lane and the power-disconnect
operator ready, start calibration:

```bash
EE403W_WHEEL_FEEDBACK=1 EE403W_PHYSICAL_MOTION_TRACE=1 \
  ros2 launch robot_bringup physical_nav.launch.py \
  config_path:="$HOME/.config/ee403w/robot-feedback-powered.toml" \
  enable_motion:=true manual_slam_validated:=true calibration_only:=true \
  2>&1 | tee "$RUN/calibration.log"
```

From the operator terminal, run the minimum forward and slowed-recovery
reverse points before measuring the four existing speed caps. Each
one-second pulse has its own authorization and STOP/DISARM check.

```bash
./scripts/calibrate_physical.sh batch "$RUN/pulses" --seconds 1 \
  --trial forward-low:forward:0.025 --trial reverse-low:reverse:0.020 \
  --trial forward:forward:0.05 --trial reverse:reverse:0.04 \
  --trial left:left:0.4 --trial right:right:0.4
```

Stop on a stall, excess excursion, sustained overshoot of a physical cap,
source interruption, or unconfirmed DISARM. Review actual peaks and stop
tails on the intended demonstration surface and load. If the stationarity
and stopping evidence is acceptable, draft with the existing v3 low-turn
receipts:

```bash
./scripts/calibrate_physical.sh draft "$RUN/validated-geometry-feedback-draft.json" \
  "$RUN"/pulses/*/result.json \
  "$V3_RUN"/pulses/ccw-low-*/result.json "$V3_RUN"/pulses/cw-low-*/result.json
```

If the older run lives elsewhere, point `V3_RUN` to the directory
containing its `pulses` subdirectory. Keep the physical disconnect
operator present during the initial approved autonomous run. Observe
one forward SlowZone hold or detour and the subsequent replan or safe
recovery before relying on the rover in a tighter layout.

## Historical v3 startup evidence

### What the Pi recordings established

In the v2 CCW bag, the smoother reached +0.08 rad/s and the final
command stayed positive through the stall. The Uno acknowledged
`−29/+28` on the ramp and `−47/+45` on the plateau. The left encoder
reached −187 counts. The right reached −4 counts by 309 ms and stayed
there. The base reported the stall at 842 ms. Collision Monitor
reported an invalid source 303 ms later. Neither the smoother nor
Collision Monitor cut the command before the stall.

The previous open-loop CCW trial at the same request moved both wheels
after `−56/+56` permille. Historical straight trials broke away around
60 permille in each direction. These are observed operating points.
The new CCW start uses 60 permille per wheel. Straight assist is limited
to near-straight starts from rest at or above 0.010 m/s forward or
0.015 m/s reverse, and only when both ordinary duties are below 60.
There is no added holding duty. The paired start still has one attempt
per continuous request, yields to zero immediately, and cuts out when
both wheels move or either reaches its target.

The successful v2 CW bag had one `+104/−104` ACK at 218 ms. Two-wheel
motion was observed around 240 ms. The peak of 0.17253 rad/s was sampled
at 341 ms, before the ordinary-duty ACK at 354 ms. The settled
ordinary-duty peak was 0.08142 rad/s and its median was 0.06433 rad/s
in magnitude. The CW duty and handoff timing are unchanged for this
targeted retest. Compare both the startup peak and the stopping yaw
on the intended floor before approving v3. The v2 receipt's 17 late
samples include 16 with both wheels beyond the paired-motion threshold.

The motor-disabled comparison recorded peak poll gaps of 46 ms for
hardware only and 93 ms for the full preview. The successful CW pulse
peaked at 39 ms. All three were below the 150 ms deadline, so this
retest requires no separate Pi timing campaign.

## Transfer and build

After deployment authorization, run on the Mac:

```bash
cd ~/Documents/ee403w_physical_integration
git status --short --branch
git rev-parse HEAD
git bundle create ~/ee403w-physical-feedback.bundle refs/heads/codex/physical-robot-integration
scp ~/ee403w-physical-feedback.bundle robot@lidarbot.local:~/
```

On the Pi, build in a new worktree beside the existing candidate. Save
the local configuration and leave earlier recordings and worktrees in place.

```bash
cd ~/ee403w_group5
tar -czf "$HOME/ee403w-config-before-feedback-$(date +%Y%m%d-%H%M%S).tar.gz" -C "$HOME/.config" ee403w
git fetch "$HOME/ee403w-physical-feedback.bundle" refs/heads/codex/physical-robot-integration
git worktree add --detach "$HOME/ee403w_hardware_feedback" FETCH_HEAD
cd ~/ee403w_hardware_feedback
source /opt/ros/jazzy/setup.bash
[ -d ros2_ws/src/sllidar_ros2 ] || vcs import ros2_ws/src < ros2_ws/dependencies.repos
(cd ros2_ws && colcon build --symlink-install --packages-select \
  sllidar_ros2 robot_mock robot_base_bridge robot_explorer robot_bringup)
```

Copy only the measured `[body]` table from the repository TOML into
new local files. Check the inherited serial selections against the Pi's
device list.

```bash
python3 - <<'PYCONF'
from pathlib import Path
import re
import tomllib

root = Path.home() / ".config/ee403w"
pattern = r"(?ms)^\[body\]\n.*?(?=^\[|\Z)"
body = re.search(pattern, Path("config/robot.toml").read_text())[0]
for source, dest, motion in (
    ("robot-experimental-preview.toml", "robot-feedback-preview.toml", False),
    ("robot-autonomous.toml", "robot-feedback-powered.toml", True),
):
    content, count = re.subn(pattern, lambda _: body, (root / source).read_text())
    assert count == 1 and tomllib.loads(content)["safety"]["motors_enabled"] is motion
    with (root / dest).open("x") as out:
        out.write(content)
PYCONF
ls -l /dev/serial/by-id/
```

Run this setup in each fresh Pi terminal. Create the run directory once
and use the same path for the launch, recorder and operator notes.

```bash
cd ~/ee403w_hardware_feedback
source /opt/ros/jazzy/setup.bash
source ros2_ws/install/setup.bash
export LIDAR_ROBOT_ROOT="$PWD" PYTHONPATH="$PWD/src${PYTHONPATH:+:$PYTHONPATH}"
export ROS_DOMAIN_ID=83 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
unset ROS_STATIC_PEERS EE403W_PHYSICAL_MOTION_TRACE EE403W_VALIDATED_GEOMETRY_FILE EE403W_WHEEL_FEEDBACK
export RUN="$HOME/rover-runs/physical-feedback-01"
mkdir -p "$RUN"
git rev-parse HEAD | tee "$RUN/commit.txt"
./scripts/test.sh all
git diff --check
```

## Motor-disabled preview

```bash
ros2 launch robot_bringup physical_explore.launch.py \
  config_path:="$HOME/.config/ee403w/robot-feedback-preview.toml" \
  enable_motion:=false autonomous:=false 2>&1 | tee "$RUN/preview.log"
```

In a second terminal with the same setup:

```bash
ros2 topic hz /scan
ros2 topic hz /odom
ros2 topic echo /physical/encoders --once --full-length
ros2 run tf2_ros tf2_echo base_link laser
ros2 run tf2_ros tf2_echo map base_link
ros2 service call /physical_base/stop std_srvs/srv/Trigger '{}'
```

Stop each continuous inspection with Ctrl-C before running the next.
Expect roughly 10 Hz scans, continuous odometry, correctly signed
hand-pushed translation and yaw, a stable map, and confirmed DISARM.
Verify cardinal LiDAR targets and independently inspect occlusion around
the tires and caster. Follow the [sensor and watchdog checks](docs/RUNBOOK.md#consolidated-geometry-deployment-calibration).
Confirm the complete rigid outline and the caster sweep. Reuse the
measured axle-relative extents if hardware is unchanged. End the preview
with Ctrl-C after acknowledged DISARM.

## Historical v1 clockwise evidence

The failed `cw-low-20261208T035747Z-b2eab3cc` bag used
`wheel-feedback-v1`. Time below is relative to the first recorded upstream
command.

| Stage | Recorded evidence |
|---|---|
| Upstream | `−0.08 rad/s`, 51.6 ms median spacing, 53.7 ms maximum |
| Smoother | `−0.05` at +26.6 ms, then `−0.08` at +77.0 ms |
| Final velocity | `−0.05` at +50.7 ms, then `−0.08` at +119.8 ms, every recorded pre-fault sample negative |
| Uno drive ACK | `(+27, −29)` at +92.5 ms, then `(+44, −47)` at +219.3 ms and on four ensuing writes |
| Encoders / odometry | Raw left +164, right +3 by the fault; about 2.71 mm axle displacement and −0.0161 rad yaw |
| Fault and source stop | Stall reported at +866.8 ms. The first recorded final zero and `invalid source` followed at +1186.6 ms |

The initial −0.05 rad/s command assigned the wheel signs outside the
assist band. The −0.08 rad/s command kept those signs, so v1 never
sent the paired duty. v2 evaluates band entry on each drive update,
allows one attempt during a continuous nonzero request, and starts
the existing 200/400 ms timers at the first assisted output. A dip or
reversal cancels the active assist without replenishing it. A final zero
cancels it immediately. The duty and timer limits are unchanged.

Right duty −47 did not start sustained motion under this load. The earlier
0.16 rad/s trial broke away at +104/−104 as a pair, with no measurement
of whether the right wheel can **continue** at ordinary −47 permille.
Feedforward is unchanged. With assistance observed, the batch reports
`post_assist` ordinary duties and late signed wheel speeds. It requires
both wheels to still turn in the expected directions after the first
ordinary-duty ACK and 150 ms of settling, near the end of the command
plateau. Treat this as operating evidence under the tested condition.

## One supervised loaded calibration batch

Use a clear lane and a second operator at the physical power disconnect.
Obtain explicit powered authorization. Leave Foxglove off for this run.

```bash
export EE403W_WHEEL_FEEDBACK=1 EE403W_PHYSICAL_MOTION_TRACE=1
ros2 launch robot_bringup physical_nav.launch.py \
  config_path:="$HOME/.config/ee403w/robot-feedback-powered.toml" \
  enable_motion:=true manual_slam_validated:=true calibration_only:=true \
  2>&1 | tee "$RUN/calibration.log"
```

In the operator terminal, start with the decisive clockwise case:

```bash
./scripts/calibrate_physical.sh batch "$RUN/pulses" --trial cw-low:right:0.08
```

Verify short clockwise motion with both wheels rolling and confirmed
DISARM. Continue with the remaining presets using the same directory:

```bash
./scripts/calibrate_physical.sh batch "$RUN/pulses"
```

The second command reuses valid matching receipts and asks for
`AUTHORIZE` before each remaining pulse. It tests 0.08 rad/s in both
turn directions, 0.025 m/s forward, 0.020 m/s reverse, and the four
full-cap directions.
After inspecting a failure, select the same label with `--trial`.
Use `--retest` for an independent repeat of a previously passing trial.
Each attempt writes a separate bag, recorder log, and result or failure
receipt. Ctrl-C cancels the pulse and invokes STOP/DISARM if preparation
was attempted. An interrupted attempt must be retried by explicit operator
action.

Require sustained motion in both expected encoder directions, bounded
actual speed and yaw, and a zero command followed by stationary
odometry and acknowledged DISARM. Inspect medians, peak motion, opening
latency, straight-line drift, angular drift and stopping distance/yaw.
Compare encoder travel and yaw against floor marks. Investigate sustained
overshoot of the configured caps, one-wheel motion, uncommanded drift,
encoder gaps reaching 150 ms, source stops, and any missing confirmation
before continuing. Repeat the loaded conditions needed to establish a
conservative bound on the intended surface, load and battery.

If timing is unstable, compare the upstream command stamps with
`encoder_poll_gap_ms`, serial request duration and retry duration in the
bag. If available, run `vmstat 1 > "$RUN/pi-load.txt"` in a separate
terminal and stop it after the trial. A large poll gap with ordinary
serial request duration suggests scheduling delay. A long request with
normal poll cadence calls for serial investigation. Repeat motor-disabled
with no bag or viewer, then add each client separately. The existing
150 ms smoother timeout and encoder deadline apply throughout.

## Geometry approval and the first autonomous run

Keep the historical open-loop observations for comparison. To draft a
feedback-specific profile, use only the passing receipts from the new
loaded batch. Enter the measured axle extents and minimum 0.02 m margin.
Adopt evidence-backed stopping bounds above the observed maxima with
allowance for load, surface, sensor and actuation delay. The script writes
all checks unapproved. Save cardinal-target, recovery-coverage, loaded
stopping, watchdog and motor-free evidence with the run. An operator must
review and approve each check before promoting the draft.

```bash
./scripts/calibrate_physical.sh draft "$RUN/validated-geometry-feedback-draft.json" \
  "$RUN"/pulses/*/result.json
```

After review and approval, install the reviewed file locally. Keep the
original evidence and draft alongside the run.

```bash
cp -i "$RUN/validated-geometry-feedback-draft.json" \
  "$HOME/.config/ee403w/validated-geometry-feedback.json"
```

After separate authorization for powered autonomy, use a new terminal
with the shared setup and select the reviewed profile.
Keep the disconnect operator beside the rover. Start a lean bag before
launch and add Foxglove after timing is stable.

```bash
export EE403W_WHEEL_FEEDBACK=1
export EE403W_VALIDATED_GEOMETRY_FILE="$HOME/.config/ee403w/validated-geometry-feedback.json"
ros2 launch robot_bringup physical_explore.launch.py \
  config_path:="$HOME/.config/ee403w/robot-feedback-powered.toml" \
  enable_motion:=true manual_slam_validated:=true autonomous:=true \
  2>&1 | tee "$RUN/autonomous.log"
```

In two separate terminals:

```bash
ros2 bag record -o "$RUN/autonomous" --topics \
  /scan /tf /tf_static /map /odom /plan /cmd_vel_nav /cmd_vel_smoothed /cmd_vel \
  /collision_monitor_state /physical/encoders /physical/timing /physical/base_fault \
  /exploration/complete /rosout
```

```bash
ros2 launch foxglove_bridge foxglove_bridge_launch.xml
```

Connect to `ws://lidarbot.local:8765` with the 3D panel fixed frame set
to `map`. Show `/map`, `/scan`, `/plan` and `/odom` and plot the three
velocity stages. Check a detour, a bounded retreat or stationary trapped
stop, and stationary autonomous completion. Keep the stationary ending
and logs in the same run directory.

```bash
ros2 service call /physical_base/stop std_srvs/srv/Trigger '{}'
```

Disconnect motor power immediately for unsafe motion or unconfirmed
STOP. Stop the launch and recorder after the rover is stationary.

## Rollback

Confirm STOP/DISARM, disconnect motor power and stop the latest launch.
Use a fresh shell and the prior Pi worktree and overlay.

```bash
cd ~/ee403w_hardware_candidate
git rev-parse HEAD
source /opt/ros/jazzy/setup.bash
source ros2_ws/install/setup.bash
export LIDAR_ROBOT_ROOT="$PWD" PYTHONPATH="$PWD/src${PYTHONPATH:+:$PYTHONPATH}"
export ROS_DOMAIN_ID=83 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
unset ROS_STATIC_PEERS EE403W_PHYSICAL_MOTION_TRACE EE403W_VALIDATED_GEOMETRY_FILE EE403W_WHEEL_FEEDBACK
ros2 launch robot_bringup physical_explore.launch.py \
  config_path:="$HOME/.config/ee403w/robot-experimental-preview.toml" \
  enable_motion:=false autonomous:=false
```

## Calibration evidence and controller design

Of 16 archived Pi JSON files, 12 showed both wheels moving, three
showed one-wheel clockwise stalls, and one interrupted forward recording
was empty. The three 0.08 rad/s clockwise attempts at +56/−56 permille
moved the left encoder 298–342 counts and the right −1 to +2. At
0.16 rad/s, +104/−104 permille started both wheels in one trial and
produced −0.18148 rad/s median. This establishes an observed successful
operating point under one load. The precise right-wheel breakaway duty
remains unknown.

At +0.05 m/s the open-loop median speeds were 0.06336 and 0.06138 m/s.
At −0.04 m/s the median magnitudes were 0.04777 and 0.04681 m/s.
The absolute turn medians spanned 0.11259–0.41818 rad/s left and
0.23545–0.45583 rad/s right at a 0.4 rad/s request.
The sampled stopping maxima were 2.71 mm forward, 2.54 mm reverse,
0.00376 rad CCW and 0.00434 rad CW. The longest zero-to-still and
command-to-motion observations were 185 ms and 566 ms. These historical
observations leave the adopted bounds blank. The unapproved draft is
in the Mac calibration directory with the source JSON filenames.

The controller uses direction-specific feedforward, bounded proportional
per-wheel correction (at most 18 permille) and encoder freshness measured
with the steady clock. Positive trim requires motion from each commanded
wheel. The supervised low-speed CW startup uses up to 104 permille on
both wheels during initial breakaway for up to 200 ms of host
eligibility. It drops the assist as soon as both wheels roll or either
reaches its target and inhibits the session if paired motion fails by
400 ms. Other commanded-wheel stalls inhibit at 650 ms. Zero, tiny targets and reversals while the wheels are still moving against the
request receive zero duty. After the last drive frame, the firmware's
existing TTL remains the hard backstop if the host cannot run. Validate
the startup strategy at the lowest commanded rates and include its
effect in the loaded stopping review. The trace records requested twist
and acknowledged electrical duty alongside the measured wheel and body
speeds.

Clearance uses the measured asymmetric axle-relative polygon in the
costmaps and frontier evaluator. A matching approved profile provides the
swept recovery and loaded stopping bounds. The reverse HardStop now
extends to +0.28 m at its front to cover the padded chassis nose, and
the reverse SlowZone extends to the same front boundary. They retain
their rear and lateral coverage, 80% reverse slowdown and
`min_points: 1`. Unknown sensor/TF conditions still stop motion.

The historical 348 ms encoder polling gap and 327 ms upstream gap
justify testing recorder and viewer cost independently. Encoder recovery,
smoothing timeouts and firmware TTL are unchanged. Trace serialization
runs only with an active subscriber. The batch opts in to the detailed
trace and uses a focused topic set. Calibration omits the planning,
recovery and navigator processes while keeping the local costmap and
Collision Monitor active. The actual scheduling cause needs a
Pi run with process-load and timing samples.

## Local replay and software evidence

The feedback candidate passed 478 unit tests on macOS, and the full
Ubuntu ARM64 Jazzy run passed 478 unit and 17 integration tests. The
integration tests cover final-velocity stops, shortened recovery, both
recorded rear layouts, lease/source loss, and the physical base feedback
path with a simulated Uno. The shortened-recovery fixture advances pose
in steps smaller than its clearance margin so asynchronous TF and odometry
delivery exercises a physically plausible transition. A separate Jazzy
smoke test confirmed recorder discovery, SIGTERM bag finalization, result
generation and resume with synthetic telemetry. Physical stopping,
clockwise breakaway and speed regulation still need the loaded Pi batch.

The 291 s backup recording produced only two accepted poses with the
existing physical mapper. Loop closure off and a 30-scan buffer gave
the same largest measured axle correction, 0.233 m. The 130 s
`demo-responsiveness-01` replay isolated the slow-motion scan admission
thresholds:

| Mapper settings | Accepted poses | Largest axle correction | Largest yaw correction |
|---|---:|---:|---:|
| Existing physical configuration | 2 | 0.274 m | 0.325 rad |
| Existing thresholds, loop closure off | 2 | 0.274 m | 0.325 rad |
| 0.05 m and 0.05 rad thresholds, loop closure on | 16 | 0.191 m | 0.031 rad |
| Same thresholds, loop closure off, 10-scan buffer | 16 | 0.191 m | 0.031 rad |
| Same thresholds, loop closure off, 30-scan buffer | 16 | 0.191 m | 0.031 rad |

The candidate uses the denser admission thresholds. It retains the
existing loop closure, matching buffer and source-stamped TF. These
replays share the recorded scan and odometry inputs and do not use
the original SLAM transform. They lack independently measured walls
and a long revisit. Compare drift, loop closure and CPU behavior in the
supervised Pi run before adopting further mapper changes.

The physical branch keeps the existing NavFn/RPP speed limits, bounded
recovery choices, independent Collision Monitor and STOP/DISARM path.
The simulator-only sensor delay, truth, recovery adapter and scan buffer
remain on the simulation branch.

At the previous physical baseline `0e1700c`, the Mac unit suite
and local Ubuntu ARM64 Jazzy suite passed 461 unit tests and all 16
integration tests. The tests cover the quiet ENC miss, verified STOP,
immediate bounded retry, expired retry, corrupt response, invalid
odometry and loss of authorization. The approved-geometry requirement,
frontier fallback and fresh-map completion also have automated checks.
No Pi device or powered hardware was used.

The transferred explorer ran on the accepted simulator as a separate
narrow-corridor regression. It completed in 521 s with 17,191 of 17,191
independent reachable cells mapped, zero contacts, 4.91 cm wall error
p95 and a stationary stop. It used explorer source `468f6e4` with the
accepted `40f4990` simulator. Later explorer code preserves optional TF
diagnostic timing and leaves ordinary decision behavior unchanged.
The replay maps, regression bag and software test logs are preserved in
the Mac simulation workspace under `data/benchmarks`.

## Directional departure validation after recovery-01

The recovery-01 bag shows why the second and third frontiers failed. NavFn
saw free axle cells through the corner approach. The physical monitor
saw lethal obstacle returns inside the forward SlowZone, where the
0.05 m/s request became 0.01 m/s. Wheel-feedback-v5 correctly held
zero duty at that velocity. The bounded retreats themselves succeeded.

The start of the bag clock in the table is 1796717000. Scan rays are
zero-indexed. Points are metres in `base_link` at the monitor transition,
reconstructed using the scan stamp, interpolated odom TF and recorded
static mount. The recording's `base_link -> laser` yaw was π. Keep the
Pi's verified local mount configuration.

| Time offset (s) | Rays | Axle-frame returns (x, y) |
|---:|---|---|
| 66.966 | 642 | (0.6363, −0.4973) |
| 78.052 | 644 | (0.6466, −0.4967) |
| 87.544 | 643–645 | x 0.6382–0.6483, y −0.4996 to −0.4894 |
| 100.147 | 645–646 | x 0.6442–0.6485, y −0.5000 to −0.4942 |

These returns are outside forward HardStop and marked lethal (100) in
the recorded local costmap. The 80.685 and 87.440 plans share their
first 0.39 m, although the goals are 0.369 m apart. The explorer's
0.35 m endpoint suppression could therefore accept the third goal
even before its nine-second expiry. The 75.907 and 97.012 retreats
both cleared the slowdown initially. The subsequent plans rejoined
the same departure, and the rover ended within about 2.2 mm of the
third goal's dispatch pose. That is zero useful net progress after
measured travel. The first retreat also made roughly 0.15 m of
progress, and navigation then reached its first frontier. The first
progress failure preceded the corner slowdown. During the
spin-to-translation transition the curve guard reported clear, final
velocity followed the governor, and travel was roughly 17 mm. The
slow inner wheel measured about 0.006 m/s near the failure. The
bag's 1 Hz encoder diagnostics cannot resolve the intervening PWM
updates or establish a drivetrain fault mechanism for that interval.

The approved V5 launch now searches axle position and heading with the
directional monitor envelopes and padded stopping footprint. When a
grid-centred departure is unavailable, it can check a short rolling
connection from the measured axle pose. A forward monitor hold followed
by recovery can exclude the failed departure during replanning and
validation of nearby frontiers. The explorer also distinguishes measured recovery followed
by no net progress from a stationary failure. This launch retains
Jazzy RPP and its collision check, the V5 governor, Collision Monitor,
and the same bounded Physical BackUp. The approach heading threshold
and frontier standoff come into play before commands reach the
collision monitor. The production monitor and the loaded V5 envelope
are unchanged.

### Motor-free regression replay

In the Jazzy VM, source the built overlay and run the test fixture in
an isolated local ROS domain. Use the real approved V5 profile.

```bash
source /opt/ros/jazzy/setup.bash
source ros2_ws/install/setup.bash
export LIDAR_ROBOT_ROOT="$PWD" PYTHONPATH="$PWD/src${PYTHONPATH:+:$PYTHONPATH}"
export ROS_DOMAIN_ID=229 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
unset ROS_STATIC_PEERS
profile="$HOME/Documents/ee403w_calibration/recovery-01/validated-geometry-v5.json"
for scene in recorded mirrored corner doorway corridor trapped explore furnished; do
  python3 tests/replay_physical_navigation.py "$profile" "$scene" "/tmp/physical-replay-$scene" || break
done
```

The corner scene reconstructs the leading obstacle from the recorded
returns. The replay uses the real Jazzy Navigator, RPP, smoother,
governor, Collision Monitor, directional planner and Physical BackUp.
In the two exploration scenes the real explorer consumes a grid built
from synthetic scans. The fixture provides timing, transforms, lease
services and an idealized axle plant constrained by V5 operating speeds.
Ground-truth rectangles determine body contacts separately from the
costmap. The replay checks the navigation and recovery chain in these
scenes. Physical SLAM accuracy, sustained motor torque and Pi sensor
scheduling still need live evidence.

Jazzy VM results with the installed profile:

| Scenario | Outcome |
|---|---|
| Recorded corner and mirror | Reached both targets after one 0.151–0.154 m retreat each. The rover departed on the clear side. |
| Offset corner | Reached the target after one 0.152 m retreat. |
| Doorway | Reached the target directly. |
| Narrow corridor | Reached the target. One run briefly lost the fresh global costmap and took a bounded retreat before continuing. |
| Trapped | Recovery rejected with code 714. Stationary from dispatch through abort. |
| Scan-built room | COMPLETE, 100% ground-truth free-area coverage, and two confirmed simulated stops. |
| Scan-built furnished room | COMPLETE, 97.35% ground-truth free-area coverage, and two confirmed simulated stops. |

Every run ended stationary with zero body contacts. The final build
passed 504 Mac and 504 Jazzy unit tests, 18 Jazzy integration tests,
and the installed-profile integration retest. The single-core ARM VM
corner run measured 50 ms median and 77 ms p95 planning times. Planner
CPU fell from about 42 seconds to 5 seconds per corner run after moving
the search to one worker and using a single ROS executor. Peak planner
RSS in the final replays was about 98 MiB. These timings are from the VM.

### Incremental Pi update

Push the committed physical branch from the Mac.

```bash
cd ~/Documents/ee403w_physical_integration
git push origin HEAD:refs/heads/codex/physical-robot-integration
```

Stop the existing launch before updating. If the Pi still has local
edits to the decision period or collision-monitor test window, save
the patch before pulling. This launch accepts `decision_period_s:=3.0`,
and the fixture's observation window already allows five seconds.

```bash
cd ~/ee403w_hardware_feedback
git status --short
git pull --ff-only origin codex/physical-robot-integration
source /opt/ros/jazzy/setup.bash
export ROS_DOMAIN_ID=83 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
unset ROS_STATIC_PEERS
export LIDAR_ROBOT_ROOT="$PWD"
export PYTHONPATH="$PWD/src${PYTHONPATH:+:$PYTHONPATH}"
cd ros2_ws
colcon build --symlink-install --packages-select robot_base_bridge robot_bringup robot_explorer
cd ..
source ros2_ws/install/setup.bash
ros2 pkg executables robot_base_bridge | grep physical_path_planner
./scripts/test.sh all
EE403W_RECOVERY_TEST_PROFILE="$HOME/.config/ee403w/validated-geometry-v5.json" \
  python3 -m unittest discover -s tests/ros2_integration -p test_physical_collision_monitor.py -v
```

Use the exact approved profile path from the previous successful run
if it differs from the example. The ten V5 calibration receipts and
the approved envelope remain applicable to the unchanged controller,
geometry, and speed/duty caps. Retain their original files. Arduino
firmware and serial configuration stay in place.

### One supervised departure trial

Use the shell environment above in each terminal. Keep a second
operator at the physical motor power disconnect. Start with the rover
stopped, a visible corner and a clear alternate route. Place all
obstacles while stopped. Use the existing approved Pi configuration.

```bash
export RUN="$HOME/rover-runs/directional-$(date +%Y%m%d-%H%M%S)"
mkdir -p "$RUN"
printf '%s\n' "$RUN"
ros2 bag record -o "$RUN/bag" --topics \
  /scan /tf /tf_static /map /odom /plan /local_plan \
  /global_costmap/costmap /local_costmap/costmap /collision_monitor_state \
  /cmd_vel_nav /cmd_vel_smoothed_raw /cmd_vel_smoothed /cmd_vel \
  /physical/path_feasibility /physical/recovery /physical/curve_guard \
  /physical/encoders /physical/motion_trace /physical/timing /physical/base_fault \
  /physical/frontier_timing /exploration/complete /rosout
```

After powered authorization, use the same printed `RUN` in the launch
terminal. Keep Foxglove off until command, scan and TF timing are stable.

```bash
export EE403W_WHEEL_FEEDBACK=1 EE403W_PHYSICAL_MOTION_TRACE=1
export EE403W_VALIDATED_GEOMETRY_FILE="$HOME/.config/ee403w/validated-geometry-v5.json"
set -o pipefail
ros2 launch robot_bringup physical_explore.launch.py \
  config_path:="$HOME/.config/ee403w/robot-feedback-powered.toml" \
  enable_motion:=true manual_slam_validated:=true autonomous:=true \
  decision_period_s:=3.0 2>&1 | tee "$RUN/launch.log"
```

Expect a distinct departure around the corner, or one bounded recovery
followed by a distinct feasible plan. Require continued measured
progress, a completed frontier and confirmed STOP/DISARM. An
unavailable safe departure must stay stationary after STOP/DISARM.
Treat contact, repeated returns to the same slowdown corridor,
unexpected rotation, stale scan/TF, or missed STOP/DISARM as failures.
Keep this command available throughout, and cut motor power if stop
cannot be confirmed immediately.

```bash
ros2 service call /physical_base/stop std_srvs/srv/Trigger '{}'
```

Confirm zero movement and DISARM, then interrupt the launch and the
recorder. Save `ros2 bag info "$RUN/bag"` with the console log.
If the new planner cannot pass the supervised trial, stop the rover,
confirm DISARM, and interrupt the launch before rolling back. The
previous recovery implementation remains at `b975ad8`.

```bash
cd ~/ee403w_hardware_feedback
git switch --detach b975ad871143436f9a9c975ca2c2e50a0373d6cc
source /opt/ros/jazzy/setup.bash
cd ros2_ws
colcon build --symlink-install --packages-select robot_base_bridge robot_bringup robot_explorer
cd ..
source ros2_ws/install/setup.bash
```

## Startup correction after directional-01

The Pi stayed at map pose (0, 0, 0) throughout all nine validation
requests. The bag has no navigation goal dispatch, no final velocity
samples, and no recovery command. The first request hit the search
deadline after 1.018 s. The next eight returned no directional route
in 0.358–0.915 s. The archived input snapshots reproduced the rejection
for all nine requests with a larger offline search budget.

The startup SLAM map stayed at 1,912 free, 166 occupied, and 3,142
unknown cells at 0.05 m resolution. At the validation requests the
recorded pose age was 0.008–0.036 s, global costmap age 0.285–1.313 s,
and scan age 0.110–0.187 s. The two repeated goals reconstructed from
the SLAM grid and frontier ranking were (−1.412, −0.235, +2.672 rad)
and (−0.562, −0.185, −2.467 rad).

The start was about 12 mm east and 15 mm south of its lattice centre.
A forward step was available. Both rearward approaches required a
larger turn. On that turn, the padded lattice mask put lethal side-wall
cells at y ≈ −0.785 m and +0.815 m inside the rotating slowdown square.
The actual closest laser return was 0.809 m to the precision of the
recording. The square's corner radius is 0.778 m. The map already
covered the complete padded body sweep at the start. Allowing unknown
cells as an offline counterfactual still left both routes infeasible.
With the start turn cleared, the original goal positions and headings
still lacked a feasible approach. The existing 0.43 m frontier standoff
is retained.

The physical planner can resolve the discrepancy only at its live
start pose. It requires a fresh 360° scan, timestamped odom TF, no
missing angular sector of 0.08 rad or more, and clearance
outside the full turn envelope plus the approved body margin and beam
spacing. It independently checks the entire padded body disk against
occupied and unknown map cells. The existing signed stop, directional
checks, and Collision Monitor still apply to the rest of the path.
An explicit frontier-validation request can return a safe viewing pose
within 0.26 m of the requested goal, with a similar viewing direction
and at least 0.15 m of progress toward it. The original goal takes
priority when feasible. The explorer adopts a genuine substitute and
retains original goals through ordinary grid rounding.

The explorer treats timeouts and unavailable inputs as transient. It
does not suppress the goal for a transient failure. It skips geometrically
rejected viewpoints while the SLAM geometry remains the same, and
requests STOP/DISARM if that exhausts the candidates, three transient
failures occur consecutively, or six total validation failures occur in
the same planning episode. Confirmed stop ends in TRAPPED rather than
COMPLETE. A planner reply received after its request deadline cannot
prepare motion.

### Reproduce the recorded startup

From a built Jazzy overlay, use the actual approved V5 profile and an
isolated test domain. The fixture preserves the recorded SLAM grid and
initial 180° LiDAR scan. Once moving, its scans come from wall segments
reconstructed from the actual returns. It runs the physical explorer
and the same Nav2 governor, Collision Monitor and recovery endpoints as
the other scenes. It checks the first frontier and confirmed stop. Coverage of the real room remains a live hardware measurement.

```bash
export ROS_DOMAIN_ID=229 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
unset ROS_STATIC_PEERS
profile="$HOME/Documents/ee403w_calibration/recovery-01/validated-geometry-v5.json"
taskset -c 0 python3 tests/replay_physical_navigation.py "$profile" startup /tmp/physical-replay-startup
```

The single-core ARM Jazzy replay turned from the recorded start,
reached its first frontier after 1.12 m of displacement, and confirmed
STOP/DISARM with zero contacts. Its 55 planner requests took 41 ms
median, 461 ms p95, and 562 ms maximum. Planner CPU time was 5.43 s
over 49.4 s elapsed, with about 97 MiB peak RSS. This is host
qualification under CPU affinity, with Pi timing still a live check.

The reconstructed corner recovered through a 0.154 m reverse and a
distinct departure. Doorway and corridor targets succeeded. The
furnished exploration completed with 97.54% independently measured
free-area coverage. The trapped scene stayed still and returned code
714. Every check ended stationary with zero contacts.

### Incremental Pi deployment

Use the Mac push and Pi commands in the preceding section. Rebuild
only the three changed ROS packages, `robot_base_bridge robot_bringup
robot_explorer`. Run the full suite and the installed-profile retest
before using the updated overlay. Reuse
the ten V5 calibration receipts, the installed approved V5 profile,
the local 180° LiDAR setting, and `decision_period_s:=3.0`. Firmware
and all speed, duty, watchdog and stop settings are unchanged.

The supervised procedure remains the recorded corner test above.
The additional startup pass condition is a successful
`PhysicalFrontier` validation, a dispatched viewing pose in
`/physical/path_feasibility`, measured progress, the frontier result
and confirmed STOP/DISARM. The existing recording was enough to
diagnose this failure. A powered run is the deployment acceptance
check.

## Directional planner performance after directional-02

The Pi 4 at 1.2 GHz completed two of six requests against the recorded
startup grid under the 0.9 s production deadline. Both failures in the
old 2 s geometry test exhausted the time budget. The 15 s test-only
budget let the same search prove that an exact route was infeasible.

Profiling on one ARM VM core attributed 0.518 of 0.726 seconds of the
instrumented cold request to sampling collision kernels. Rebuilding
collision masks took 0.163 of 0.194 seconds in the warm profile.
The optimized planner intersects each sampled padded rectangle with
grid rows and reuses the resulting spans. A bounded mask cache keys on
the exact relevant occupied and unknown rows, grid width, edge policy,
and swept spans. Changed occupancy uses a fresh mask. Cellwise reference
tests compare the optimized spans and masks with the original geometry
and edge rules.

The planner checks exact endpoints first and gives them at most 96 more
expansions once it has a certified frontier viewpoint. With no valid
viewpoint, search still reports deadline exhaustion or conclusive
infeasibility as appropriate. The existing 80 ms input window now
covers queued costmap and scan TF samples while keeping the established
freshness checks. The 0.9 s budget covers input waiting and search in
the existing planner worker. Geometry kernels are built on demand.

On the single-core ARM VM the cold instrumented request fell from
0.726 s to 0.123 s. Kernel time fell from 0.518 s to 0.095 s, and
mask time from 0.176 s to 0.025 s. Each benchmark group below
completed 30 of 30 requests inside the 0.9 s deadline.

| Cache state | Goal 1 p50 / p95 / max | Goal 2 p50 / p95 / max |
|---|---|---|
| Cold | 56.40 / 57.65 / 99.07 ms | 55.71 / 63.58 / 64.88 ms |
| Geometry warm, masks rebuilt | 21.79 / 22.63 / 22.64 ms | 21.75 / 22.79 / 23.52 ms |
| Warm | 0.98 / 1.01 / 1.01 ms | 0.95 / 0.97 / 1.05 ms |

With a 35% CPU quota, all recorded groups still met the production
deadline. Cold p95 varied with scheduler conditions and exceeded 300 ms
in some quota runs. The actual Pi benchmark remains the performance
check against the 300 ms target.

The optimized startup replay reached its first frontier after 1.11 m,
confirmed STOP/DISARM, and measured 52 ms p95 across 62 planner
requests. The recorded and mirrored corners completed after one
0.15 m retreat each. The doorway and corridor reached their targets,
the furnished room reached COMPLETE with 97.54% independently measured
free-area coverage, and the trapped scene returned 714 without moving.
These runs ended stationary with zero simulated body contacts.
The Mac and Jazzy unit suites passed 509 tests each, with 18 Jazzy
integration tests and a passing installed-profile retest.

### Benchmark the Pi before powering motion

Use the installed V5 profile. Each cold request resets both caches.
Geometry-warm requests keep sampled kernels and rebuild occupancy
masks, as when map content changes. Warm requests reuse both. The
benchmark prints p50, p95, maximum latency, and success rate for each
goal and cache mode. It exits nonzero if any request fails or exceeds
the production deadline, or if a group exceeds the optional p95 target.
The profile option records a separate cold cProfile sample.

```bash
cd ~/ee403w_hardware_feedback
./scripts/benchmark_directional_planner.py \
  --profile "$HOME/.config/ee403w/validated-geometry-v5.json" \
  --trials 20 --max-p95-ms 300
```

This command runs on the recorded grid without starting ROS or motor
hardware. It uses the same PyYAML dependency as physical bringup.
Use the Pi's actual results to qualify the 300 ms target. CPU
affinity and quota measurements on the ARM VM exercise timing headroom
but cannot certify the Pi's performance.

### Incremental update

Push the physical branch from the Mac as above and fast-forward the
Pi checkout with the rover stopped. Source Jazzy, rebuild only
`robot_base_bridge`, and source the overlay. Run `./scripts/test.sh all`,
the installed-profile retest, and the Pi benchmark above before
launching the existing supervised startup procedure. Keep
`decision_period_s:=3.0`, the local 180° LiDAR setting, and the
installed V5 profile. Reuse the ten calibration receipts and the
existing Uno firmware.

## Low-resource demonstration after directional-03

The powered run accepted a 28-pose route and began its initial turn.
A periodic directional replan rejected the route at 1796724696.056
with `spin_obstructed_or_incomplete_scan`. The nearest scan return was
about 0.8035 m, inside the 0.8048 m whole-spin clearance check. Nav2
cancelled FollowPath 39 ms later. The later retreat failure was a
separate stale-input stop. The bag shows a 190 ms odometry TF gap and
an odometry TF age of 209 ms at the `stale_during_sweep` decision,
above the 150 ms deadline. STOP/DISARM was confirmed. The reported
recovery undervoltage overlaps the encoder gap. The local kernel log
copy was empty, so the recording does not establish what caused the gap.

The approved V5 launch now prepares the fixed geometry kernels while
stationary. Readiness waits for warmup and all existing sensor, TF and
lifecycle checks. Nav2 checks the current path against the global
costmap at 2 Hz. It requests a new plan for a new goal, an invalid path
or after recovery. The controller and independent collision monitor
continue checking motion at their existing rates. The launch omits
the unused generic behavior and path-smoothing servers. It keeps the
velocity smoother, physical recovery and global costmap server.
Detailed motion tracing stays off unless explicitly enabled.

### Software verification

| Single-core ARM Jazzy replay | Planner requests | Result |
|---|---:|---|
| Recorded startup | 3 (previously 62) | First frontier at 1.116 m and confirmed STOP/DISARM |
| Recorded corner | 3 | Goal reached after a 0.153 m retreat |
| Mirrored recorded corner | 3 | Goal reached after a 0.151 m retreat |
| Offset corner | 2 | Goal reached without retreat |

All four ended stationary with zero detected contacts. Max startup
planning latency was 77 ms across its three requests. The Mac and
Jazzy unit suites each passed 510 tests. All 18 Jazzy integration tests
passed, as did the approved-profile retest. The integration test
checks that a valid route is reused and an invalid route is replanned.
These runs exercised the software on the ARM VM. The new candidate
still needs a supervised test on the Pi.

### Incremental update

With the rover stopped, push from the Mac and fast-forward the Pi
checkout. Retain the local configuration, approved V5 profile and
existing Arduino firmware. Run the suites with motor power disconnected.

```bash
# Mac
cd ~/Documents/ee403w_physical_integration
git push origin codex/physical-robot-integration
```

```bash
# Pi
cd ~/ee403w_hardware_feedback
git switch codex/physical-robot-integration
git pull --ff-only origin codex/physical-robot-integration
source /opt/ros/jazzy/setup.bash
(cd ros2_ws && colcon build --symlink-install --packages-select robot_base_bridge robot_bringup robot_explorer)
source ros2_ws/install/setup.bash
export LIDAR_ROBOT_ROOT="$PWD" PYTHONPATH="$PWD/src${PYTHONPATH:+:$PYTHONPATH}"
export ROS_DOMAIN_ID=83 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
export EE403W_VALIDATED_GEOMETRY_FILE="$HOME/.config/ee403w/validated-geometry-v5.json"
unset ROS_STATIC_PEERS EE403W_PHYSICAL_MOTION_TRACE
./scripts/test.sh all
EE403W_RECOVERY_TEST_PROFILE="$EE403W_VALIDATED_GEOMETRY_FILE" \
  python3 -m unittest discover -s tests/ros2_integration -p test_physical_collision_monitor.py -v
```

### One supervised demonstration

Keep Foxglove and other live visualization closed on the Pi. With
motor power disconnected, start the preview below. Check that the
red Pi power LED stays on and that /scan, /odom and /map publish.
Use a second terminal for `journalctl -kf` to watch for undervoltage.
If undervoltage recurs, keep motor power disconnected and use the
preview to demonstrate mapping. Stop the preview with Ctrl-C before
starting the powered launch.

```bash
export RUN="$HOME/rover-runs/demo-$(date +%Y%m%d-%H%M%S)"
mkdir -p "$RUN"
printf '%s\n' "$RUN"
set -o pipefail
EE403W_WHEEL_FEEDBACK=1 ros2 launch robot_bringup physical_explore.launch.py \
  config_path:="$HOME/.config/ee403w/robot-feedback-preview.toml" \
  enable_motion:=false autonomous:=false 2>&1 | tee "$RUN/preview.log"
```

In a second terminal, use the same sourced overlay, ROS environment and
printed `RUN` directory. Record only the topics needed to confirm route
selection, measured movement and safe stopping.

```bash
ros2 bag record -o "$RUN/bag" --topics \
  /odom /collision_monitor_state /cmd_vel /physical/path_feasibility \
  /physical/recovery /physical/encoders /physical/base_fault \
  /physical/timing /exploration/complete /rosout
```

After explicit powered authorization, use a clear floor with room for
the first turn and a spotter at the motor power disconnect. Keep the
local 180° LiDAR configuration, V5 profile and 3 s explorer cadence.

```bash
EE403W_WHEEL_FEEDBACK=1 ros2 launch robot_bringup physical_explore.launch.py \
  config_path:="$HOME/.config/ee403w/robot-feedback-powered.toml" \
  enable_motion:=true manual_slam_validated:=true autonomous:=true \
  decision_period_s:=3.0 2>&1 | tee "$RUN/launch.log"
```

Expect `Fixed directional geometry ready` before graph readiness.
Require a completed frontier with measured odometry progress, zero
contacts and confirmed STOP/DISARM. Stop if the red power LED goes out,
undervoltage is reported, or a sensor, encoder or motion fault occurs.
Keep the following command ready in another terminal. If stopping
cannot be confirmed immediately, disconnect motor power. Once stopped,
end the launch and recorder with Ctrl-C.

```bash
ros2 service call /physical_base/stop std_srvs/srv/Trigger '{}'
```
