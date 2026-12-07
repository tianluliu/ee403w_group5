# Supervised physical rover acceptance

Simulation `40f4990` passed nine of ten held-out missions, all with zero
contacts. See simulation acceptance record `1396437`. Experimental
physical port `12812d1` demonstrated motor-disabled mapping and controlled
forward motion. Autonomous startup hit the encoder recovery deadline.
The physical candidate still needs an isolated supervised Pi retest.

## Transfer and build

After deployment is authorized, keep motor power disconnected. On the Mac:

```bash
cd ~/Documents/ee403w_physical_integration
git bundle create ~/ee403w-physical-candidate.bundle refs/heads/codex/physical-robot-integration
scp ~/ee403w-physical-candidate.bundle robot@lidarbot.local:~/
```

On the Pi, use a separate worktree and keep the existing calibration
in `~/.config/ee403w`. Check both local TOMLs against
`ls -l /dev/serial/by-id/` and confirm the preview TOML disables the
motors. Leave the Uno firmware flashed if it reports `uno-1.1` with
capability `03`.

```bash
cd ~/ee403w_group5
git fetch "$HOME/ee403w-physical-candidate.bundle" refs/heads/codex/physical-robot-integration
git worktree add --detach "$HOME/ee403w_hardware_candidate" FETCH_HEAD
cd ~/ee403w_hardware_candidate
source /opt/ros/jazzy/setup.bash
if [ ! -d ros2_ws/src/sllidar_ros2 ]; then
  vcs import ros2_ws/src < ros2_ws/dependencies.repos
fi
(cd ros2_ws && colcon build --symlink-install --packages-select \
  sllidar_ros2 robot_base_bridge robot_explorer robot_bringup)
```

Run this setup in each Pi test, recorder, and Foxglove terminal.

```bash
cd ~/ee403w_hardware_candidate
source /opt/ros/jazzy/setup.bash
source ros2_ws/install/setup.bash
export LIDAR_ROBOT_ROOT="$PWD"
export PYTHONPATH="$PWD/src${PYTHONPATH:+:$PYTHONPATH}"
export ROS_DOMAIN_ID=83 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
unset ROS_STATIC_PEERS EE403W_PHYSICAL_MOTION_TRACE EE403W_VALIDATED_GEOMETRY_FILE
```

## Motor-disabled pipeline and encoder timing

Start with Foxglove, bags, and motion tracing off. Use the same run directory
in recorder and launch terminals.

```bash
export RUN="$HOME/rover-runs/physical-candidate-$(date +%Y%m%d-%H%M%S)"
mkdir -p "$RUN"
git rev-parse HEAD | tee "$RUN/commit.txt"
ros2 launch robot_bringup physical_explore.launch.py \
  config_path:="$HOME/.config/ee403w/robot-experimental-preview.toml" \
  enable_motion:=false autonomous:=false 2>&1 | tee "$RUN/preview.log"
```

From another Pi terminal:

```bash
ros2 topic hz /scan
ros2 topic hz /odom
ros2 topic echo /physical/encoders --once --full-length
ros2 run tf2_ros tf2_echo base_link laser
ros2 run tf2_ros tf2_echo map base_link
ros2 service call /physical_base/stop std_srvs/srv/Trigger '{}'
```

Expect approximately 10 Hz scans, continuous odometry, valid TF,
correctly signed hand-pushed motion, and acknowledged DISARM.
Verify the preview maps and shows frontiers. Repeat with a lean
recording, then add Foxglove separately. Keep the startup logs and
Pi load with the bag. Before powered testing, require fresh odometry,
no latched fault and a confirmed STOP.

```bash
ros2 bag record -o "$RUN/startup" --topics \
  /physical/encoders /physical/base_fault /diagnostics /odom /tf /tf_static /rosout
```

Compare encoder request, retry and poll-gap timings. A quiet miss
requires confirmed STOP during active motion. The single retry uses
the remaining 150 ms budget in the same callback. Drive requires fresh
encoder telemetry and a newly stamped velocity. A second miss, corrupt
frame, late reply, watchdog disarm, or unconfirmed STOP keeps motion
inhibited. Distinguish USB response delay from delayed callbacks before
restarting. The observed Pi scheduling or USB cause remains unconfirmed.

## Geometry and supervised autonomous demo

Follow the [geometry calibration](docs/RUNBOOK.md#consolidated-geometry-deployment-calibration)
for axle extents, four LiDAR targets, sensor coverage, loaded stopping,
signed turns, watchdog STOP and motor-free pipeline checks. Preserve
valid existing measurements. Measure the real body and its protrusions.
Keep the estimated dimensions outside the approval evidence. Save the
approved result at `~/.config/ee403w/validated-geometry.json`. Powered
exploration requires that profile and uses its footprint and margin for
frontiers, costmaps, Collision Monitor and bounded recovery.

Run with explicit authorization, a clear starting position and a second
operator at the physical power disconnect. Start with lean recording and
add Foxglove after stability is confirmed.

```bash
export EE403W_VALIDATED_GEOMETRY_FILE="$HOME/.config/ee403w/validated-geometry.json"
ros2 launch robot_bringup physical_explore.launch.py \
  config_path:="$HOME/.config/ee403w/robot-autonomous.toml" \
  enable_motion:=true manual_slam_validated:=true autonomous:=true \
  2>&1 | tee "$RUN/autonomous.log"
```

```bash
ros2 bag record -o "$RUN/autonomous" --topics \
  /scan /tf /tf_static /map /odom /plan /cmd_vel_nav /cmd_vel_smoothed /cmd_vel \
  /collision_monitor_state /physical/encoders /physical/timing /physical/base_fault \
  /exploration/complete /rosout
ros2 launch foxglove_bridge foxglove_bridge_launch.xml
```

Run the recorder and Foxglove commands in separate terminals. Connect
to `ws://lidarbot.local:8765`. Watch map, scan, odometry, plan and
collision state. Verify a safe detour, bounded recovery or a stationary
trapped stop, and independently observe stationary completion. Compare
wall alignment to the room. If timing investigation needs motion
tracing, enable it for a separate run and record `/physical/motion_trace`.

Keep this STOP command ready. Invoke it for contact, unexpected drive,
repeated recovery or a sensor/controller fault.

```bash
ros2 service call /physical_base/stop std_srvs/srv/Trigger '{}'
```

Disconnect motor power immediately if motion is unsafe or STOP cannot be
confirmed. Keep the stationary tail, bag, commit and launch log together.

## Rollback

Confirm STOP/DISARM, disconnect motor power and stop the candidate launch.
Use a fresh shell to avoid sourcing the candidate overlay.

```bash
cd ~/ee403w_group5
git rev-parse HEAD
source /opt/ros/jazzy/setup.bash
source ros2_ws/install/setup.bash
export LIDAR_ROBOT_ROOT="$PWD"
export PYTHONPATH="$PWD/src${PYTHONPATH:+:$PYTHONPATH}"
export ROS_DOMAIN_ID=83 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
unset ROS_STATIC_PEERS EE403W_PHYSICAL_MOTION_TRACE EE403W_VALIDATED_GEOMETRY_FILE
ros2 launch robot_bringup physical_explore.launch.py \
  config_path:="$HOME/.config/ee403w/robot-experimental-preview.toml" \
  enable_motion:=false autonomous:=false
```

The rollback reference is `a4e482cc601e86e67e097359257b4dc23360148d`.
Both original worktrees, local TOMLs and firmware remain available.

## Local replay and software evidence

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

The tested physical implementation is `0e1700c`. The Mac unit suite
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
