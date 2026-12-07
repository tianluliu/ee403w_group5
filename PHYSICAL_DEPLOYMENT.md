# Supervised physical rover acceptance

Keep motor power disconnected through transfer, build, tests, and preview.
The checked-in TOML disables motors. The existing Uno firmware can stay
flashed if it reports `uno-1.1`, capability `03`.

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
turn directions, 0.02 m/s reverse, and the four full-cap directions.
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
