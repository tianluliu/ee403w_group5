# Simulation, Physical Bringup and Foxglove Runbook

## Full autonomous simulation

### Terminal 1 — simulator + SLAM + Nav2
```bash
cd ~/ee403w_group5
source ~/.bashrc
source ros2_ws/install/setup.bash
ros2 launch robot_bringup sim_nav.launch.py
```

### Terminal 2 — Foxglove bridge
```bash
cd ~/ee403w_group5
source ~/.bashrc
source ros2_ws/install/setup.bash
ros2 launch foxglove_bridge foxglove_bridge_launch.xml
```

Find Pi IP:
```bash
hostname -I
```

Connect Foxglove to:
```text
ws://<PI-IP>:8765
```

### Terminal 3 — autonomous explorer
```bash
cd ~/ee403w_group5
source ~/.bashrc
source ros2_ws/install/setup.bash

ros2 run robot_explorer explorer_node   --ros-args   -p autonomous:=true
```

### Optional completion monitor
```bash
ros2 topic echo /exploration/complete
```

## Foxglove
Use fixed frame:
```text
map
```

Useful topics:
```text
/map
/scan
/sim/world
/sim/path
/exploration/markers
/exploration/goal_preview
```

`/sim/world` is ground-truth geometry. `/map` is SLAM output.

## Build after changes
```bash
cd ~/ee403w_group5/ros2_ws
source /opt/ros/jazzy/setup.bash

colcon build   --packages-select robot_mock robot_explorer robot_bringup   --symlink-install

source install/setup.bash
```

## Diagnostics
```bash
ros2 node list
ros2 topic list
timeout 6 ros2 topic hz /scan
timeout 6 ros2 topic hz /odom
ros2 topic info /map
ros2 run tf2_ros tf2_echo odom base_link
ros2 pkg executables robot_explorer
```

Expected explorer executable:
```text
robot_explorer explorer_node
```

## If `robot_explorer` is not found
```bash
cd ~/ee403w_group5/ros2_ws
source /opt/ros/jazzy/setup.bash
colcon list | grep robot_explorer

rm -rf build/robot_explorer install/robot_explorer
colcon build --packages-select robot_explorer --symlink-install
source install/setup.bash
```

## If `odom` does not exist
Check earlier launch output for a `mock_robot_node` crash. The simulator owns `odom -> base_link`; repeated Nav2 TF complaints can be downstream symptoms.

## Verify complex world
```bash
grep -n "build_.*world"   ~/ee403w_group5/ros2_ws/src/robot_mock/robot_mock/mock_robot_node.py   ~/ee403w_group5/ros2_ws/src/robot_mock/robot_mock/worlds.py
```

## Tests before push
```bash
cd ~/ee403w_group5
./scripts/test.sh
git diff --check
git status
```

Documented baseline:
```text
Ran 334 tests
OK
```

## Git pattern
```bash
git switch main
git pull --ff-only origin main
git switch -c <purpose-branch>
```

After successful work:
```bash
./scripts/test.sh
git diff --check
git add <intentional-files>
git commit -m "<message>"
git push -u origin <purpose-branch>
```

Avoid `git add .` when generated or third-party files may be present.

## Record exploration benchmarks

Use the normal build and full simulation above, then follow `BENCHMARKING.md`
for the opt-in explorer command, fresh-trial protocol and output interpretation.
Outputs belong under ignored `data/benchmarks/`; do not commit generated logs.

## Diagnose Nav2 controller TF failures

See `TF_DIAGNOSTICS.md` for the unchanged-stack source audit, diagnostic option,
180 s trial procedure, provenance commands and interpretation limits. Rebuild
`robot_explorer` after pulling the diagnostic extension.

## Simulator watchdog and map-quality investigation

Follow `SIM_DIAGNOSTICS.md` for exact Pi build/run/copy-back commands. Enable
`sim_nav.launch.py control_diagnostics:=true`; record `/sim/control_diagnostics`
with `/cmd_vel`, `/collision_monitor_state`, `/map` and the existing TF/sensor/
plan/rosout topics. The default launch keeps these diagnostics disabled.

## Arduino Uno firmware on macOS

Open [rover_uno.ino](../firmware/rover_uno/rover_uno.ino). Keep the MDD10A
motor supply disconnected for the first upload and USB checks. The Uno can
reset when USB serial opens. Verify that the driver PWM inputs stay low
during reset and the bootloader window before applying motor power. During
that window the Uno GPIO pins are high impedance.

### Arduino CLI

From the repository root, install the CLI and AVR board package, compile for
the Uno, then identify the port that appears when the board is connected.

```bash
brew install arduino-cli
arduino-cli core update-index
arduino-cli core install arduino:avr@1.8.8
arduino-cli compile --fqbn arduino:avr:uno --warnings all firmware/rover_uno
arduino-cli board list
```

Replace the example port with the one listed for your board. Quit any serial
monitor using that port before upload.

```bash
arduino-cli upload --fqbn arduino:avr:uno --port /dev/cu.usbmodem1201 firmware/rover_uno
```

Arduino AVR Boards 1.8.8 bundles Intel macOS compiler and upload binaries.
On Apple silicon, a `bad CPU type in executable` error means those binaries
require an Intel-compatible toolchain environment. See
[Apple’s Rosetta instructions](https://support.apple.com/en-us/102527) for
macOS releases that support it.

On Apple silicon without Rosetta, use native Homebrew tools with the same AVR
board package. The empty `compiler.path` setting lets Arduino CLI find both
AVR GCC and binutils on the supplied PATH.

```bash
brew install osx-cross/avr/avr-gcc@14
brew install avrdude
rover_build_dir="$(mktemp -d)"
PATH="$(brew --prefix avr-gcc@14)/bin:$(brew --prefix avr-binutils)/bin:$PATH" \
  arduino-cli compile --fqbn arduino:avr:uno --warnings all \
    --build-property compiler.path= --output-dir "$rover_build_dir" firmware/rover_uno
avrdude -p m328p -c arduino -P /dev/cu.usbmodem1201 -b 115200 -D \
  -U "flash:w:$rover_build_dir/rover_uno.ino.hex:i"
```

### Arduino IDE

1. Install **Arduino AVR Boards** in Boards Manager.
2. Open `firmware/rover_uno/rover_uno.ino`.
3. Select **Tools → Board → Arduino AVR Boards → Arduino Uno** and the USB
   port under **Tools → Port**.
4. Use **Verify**, then **Upload**.

### USB-only smoke check

Open a 115200 baud serial monitor with newline enabled, allow the board to
finish resetting, then send the frames below. HELLO reports firmware
`uno-1.1`, capability `03`, and DISARMED. STAT reports DISARMED, both duties and TTL at zero, and
fault NONE immediately after reset.

```text
$HELLO,1*5F
$STAT,2*0C
```

The sketch exposes both quadrature counters through the optional `ENC` request. The Pololu 37D 131:1
gearing is nominally 131.25:1, giving 8,400 counts per gearbox output
revolution with all four edges counted. Verify polarity and counts on the
bench before configuring odometry. [Pololu motor specifications](https://www.pololu.com/product/4756/specs)

Keep `safety.motors_enabled = false` throughout this integration. The next
hardware check is a wheels-up bench test of direction, duty, TTL, link loss,
and explicit re-arming while observing PWM.

## Physical robot bringup on the Pi

Use the [supervised physical candidate procedure](../PHYSICAL_DEPLOYMENT.md)
for the simulation-accepted port.

Reflash the updated [Uno sketch](../firmware/rover_uno/rover_uno.ino) using the
macOS procedure above with motor power disconnected. Keep the verified Uno
pin map and existing wiring. The earlier bench firmware reports capability
`01`; this branch needs firmware `uno-1.1` with capability `03`.

### Install and build

On Ubuntu 24.04 with ROS 2 Jazzy installed, run the following in Bash.
Use the repo's pinned C1 source dependency.

```bash
sudo apt update
sudo apt install python3-serial python3-vcstool python3-colcon-common-extensions \
  ros-jazzy-slam-toolbox ros-jazzy-navigation2 ros-jazzy-nav2-bringup \
  ros-jazzy-foxglove-bridge ros-jazzy-tf2-tools
cd ~/ee403w_group5
source /opt/ros/jazzy/setup.bash
if [ ! -d ros2_ws/src/sllidar_ros2 ]; then
  vcs import ros2_ws/src < ros2_ws/dependencies.repos
fi
cd ros2_ws
colcon build --symlink-install
source install/setup.bash
cd ..
export LIDAR_ROBOT_ROOT="$PWD"
export PYTHONPATH="$PWD/src${PYTHONPATH:+:$PYTHONPATH}"
```

For each later terminal, run:

```bash
cd ~/ee403w_group5
source /opt/ros/jazzy/setup.bash
source ros2_ws/install/setup.bash
export LIDAR_ROBOT_ROOT="$PWD"
export PYTHONPATH="$PWD/src${PYTHONPATH:+:$PYTHONPATH}"
```

### Detect both USB devices and run the raw probe

Keep the MDD10A motor supply disconnected and leave
`safety.motors_enabled = false`. Identify the devices by plugging them in
one at a time, then set `serial.arduino_port` and `serial.lidar_port` in
`config/robot.toml` to the observed by-id paths. If a device has no
persistent symlink, use its observed tty path. The defaults are development
fallbacks.

```bash
ls -l /dev/serial/by-id/ /dev/ttyACM* /dev/ttyUSB* 2>/dev/null
id -nG
```

If the serial devices are owned by `dialout` and your user lacks that
group, run `sudo usermod -aG dialout "$USER"`, then sign out and back in.

```bash
ros2 launch robot_bringup physical_hardware.launch.py probe_only:=true
```

From a second terminal with the setup above:

```bash
ros2 topic echo /physical/encoders
ros2 topic echo /diagnostics --once
ros2 topic hz /scan
ros2 topic echo /scan --once --qos-reliability best_effort
ros2 service call /physical_base/stop std_srvs/srv/Trigger '{}'
```

The probe runs the Uno and the real C1 at 460800 baud in Standard mode.
Check that HELLO shows `03`, STAT shows DISARMED with zero duty, and
STOP/DISARM is acknowledged. Rotate each wheel independently by hand.
Only its raw counter should change. Record the sign and magnitude for
forward rotation. Confirm `/scan` is in `laser`, the rate is stable, and a
flat target at a measured range agrees with the scan. Use `laser` as the
Foxglove/RViz fixed frame for this probe. Odometry and TF begin at the
calibrated hardware stage.

### Measure and enter the production values

Use `base_link` at the midpoint between the drive-wheel centers on the
axle line for x/y, with +x forward and +y left. Define its z plane at floor
height for this profile. Record the datum on the rover and in the test log.
Use metres and radians.

| Measure | Method | `config/robot.toml` field |
|---|---|---|
| Overall length and width | Measure the furthest outer front/rear and left/right extremities, including protrusions. The square chassis plate is roughly 0.31 m long. Measure across the outside of both tires since the wheels protrude past the plate. | `body.length_m`, `body.width_m` |
| Outer footprint and clearance | Project wheels, mounts, wiring, and other protrusions onto the floor. Measure vertices relative to the datum and enter the ordered convex outer envelope as a TOML array of `[x, y]` points. Choose a small positive padding from clearance and measurement uncertainty. | `body.footprint`, `body.footprint_padding_m` |
| Wheel diameter/radius | Measure the loaded rolling circumference over several marked turns on a flat surface and divide by 2π. Compare both wheels and check the result against a straight roll. | `drivetrain.wheel_radius_m` |
| Track width | Measure center of left tread to center of right tread across the drive axle. Refine against a measured in-place turn using `(right distance − left distance) / yaw change`. | `drivetrain.track_width_m` |
| LiDAR x and y | Drop a plumb line from the scan rotation center and measure its forward and left offsets from the datum. | `lidar.mount_x_m`, `lidar.mount_y_m` |
| LiDAR height | Measure floor to the scan plane with the rover on level ground. | `lidar.mount_z_m` |
| LiDAR yaw | Place a target along chassis +x. If the target's scan angle is θ, use −θ for the mount yaw and confirm with a second target to the left. Mount the scan plane level. | `lidar.mount_yaw_rad` |
| Encoder scale and direction | Mark the tire, turn an exact number of output-wheel revolutions, and divide the absolute raw count change by turns. Compare both wheels against 8,400 counts per turn. Select signs that make forward counts positive. | `encoders.counts_per_wheel_rev`, `encoders.left_sign`, `encoders.right_sign` |
| Motor direction and speed | With wheels raised, record which command sign turns each wheel forward. Confirm the motor SKU and use its rated free output speed at the appropriate voltage or a measured unloaded RPM. Refine the open-loop derate during controlled motion. | `drivetrain.left_motor_sign`, `drivetrain.right_motor_sign`, `drivetrain.output_free_speed_rpm`, `drivetrain.open_loop_derate` |

The speed and motor-direction fields are required only when opting into
motion. Footprint and padding are required for physical Nav2. The
approximately 0.152 m height is descriptive. The actual 131.25:1 Pololu
gearing and 64 counts per motor-shaft revolution using both edges of both
channels give 8,400 counts per gearbox output revolution with direct
wheel drive. Verify the exact installed SKU and wheel count on the bench.
[Pololu 131:1 gearmotor specifications](https://www.pololu.com/product/4756/specs)

### Calibrated hardware, odometry and TF

The initial calibration in `config/robot.toml` uses a 0.045 m radius
from two measured 90 mm wheel diameters and a 0.3488 m wheel-center track.
Three forward turns changed the left count from 415 to 25,461
(+25,046, about 8,348.7 per turn) and the right from −6,551 to −31,842
(−25,291, about 8,430.3 per turn). These hand measurements support retaining
8,400 counts per turn with 4× quadrature. The host applies encoder signs
+1 on the left and −1 on the right. The preliminary LiDAR transform is
x = 0 m, y = 0 m, z = 0.127 m, yaw = 0 rad. The scan axis is approximately
over the axle midpoint and aligned forward.

Keep motor power disconnected and stop the raw probe. The existing
`uno-1.1` firmware supports this stage. Use the Pi terminal setup above
and start the calibrated hardware launch.

```bash
ros2 launch robot_bringup physical_hardware.launch.py enable_motion:=false
```

Run these inspection commands individually in other sourced terminals.

```bash
ros2 topic echo /physical/encoders
ros2 topic echo /odom
ros2 run tf2_ros tf2_echo odom base_link
ros2 run tf2_ros tf2_echo base_link laser
ros2 run tf2_tools view_frames
```

Check that `base_link -> laser` has the provisional translation above and
zero rotation. Mark the rover's initial position and roll it straight
forward over a measured distance. During the roll, both normalized wheel
deltas and velocities should be positive even though the right raw count
decreases. From the initial pose, odometry x should increase by roughly the
measured distance. One full wheel turn represents about 0.283 m. Turn the
rover counterclockwise as viewed from above and check for positive yaw
change, then compare against the measured turn angle. Diagnostics report
the latest sampled deltas, so watch them while the wheels are turning.

The hardware launch owns `odom -> base_link` and publishes
`base_link -> laser` through the static mount. The controlled floor test uses the temporary footprint below. Measure the
complete outer outline, including tire-to-tire width, before final navigation
calibration. The 0.3488 m track already exceeds the approximate plate width.

Repeat the independent wheels-up safety sequence from
[physical test procedures](test_procedures.md#physical-integration-checks)
before any powered ROS command. A controlled manual-motion session later
requires measured motion settings, team authorization, a deliberate local
change to `safety.motors_enabled`, and `enable_motion:=true` in the
hardware-only launch. Use one stamped base-relative velocity publisher
with a deadman. Prepare at rest and stop through the ROS services.

```bash
ros2 service call /physical_base/prepare_motion std_srvs/srv/Trigger '{}'
ros2 service call /physical_base/stop std_srvs/srv/Trigger '{}'
```

STOP clears pending commands, sends STOP and DISARM, and holds the base
until explicitly prepared. If ROS or USB is unavailable, use the physical
motor power disconnect. The independent Uno TTL and link watchdog provide
the firmware backstop. Stop the launcher before running any direct serial
tool so the Uno has a single owner.

### First hand-pushed physical SLAM

With the rover stationary, press Ctrl-C in the calibrated hardware launch
terminal and wait for it to exit so it releases both USB devices. Keep
motor power disconnected. Use the Pi terminal setup above in each terminal.
Keep each trial in a separate directory outside the repository. The
following example uses `run-01`.

```bash
run_dir="$HOME/rover-runs/physical-slam/run-01"
mkdir -p "$run_dir/ros-logs"
git rev-parse HEAD > "$run_dir/commit.txt"
ROS_LOG_DIR="$run_dir/ros-logs" ros2 launch robot_bringup physical_slam.launch.py enable_motion:=false \
  2>&1 | tee "$run_dir/launch.log"
```

Check the live graph and start recording before moving. Run inspection
commands individually. `tf2_echo` and `topic hz` run until Ctrl-C.

```bash
ros2 node list
ros2 param get /physical_base enable_motion
ros2 param get /slam_toolbox restamp_tf
ros2 topic hz /scan
ros2 topic hz /odom
ros2 topic echo /map --once --field header --qos-durability transient_local
ros2 run tf2_ros tf2_echo map odom
ros2 run tf2_ros tf2_echo odom base_link
ros2 run tf2_ros tf2_echo base_link laser
ros2 run tf2_ros tf2_echo map laser
ros2 run tf2_tools view_frames
ros2 topic info /tf --verbose
ros2 topic info /tf_static --verbose
```

Expect `sllidar_node` on `/scan`, `physical_base` on `/odom` and
`odom -> base_link`, `physical_laser_mount` on `base_link -> laser`, and
`slam_toolbox` on `/map` and `map -> odom`. Two dynamic publishers on
`/tf` are expected because they own different edges. Check topic endpoints
and frame pairs together. A simulator, Nav2 server, or explorer in the node
list indicates another launch is running in the same ROS domain.

In a separate terminal, record the sensor stream, both TF topics, map,
and diagnostics. Explicit transient-local subscriptions capture the
latched static transform and map when the recorder joins after startup.

```bash
run_dir="$HOME/rover-runs/physical-slam/run-01"
ros2 param dump /slam_toolbox > "$run_dir/slam-params.yaml"
cat > "$run_dir/record-qos.yaml" <<'EOF_QOS'
/scan:
  reliability: best_effort
  durability: volatile
/tf_static:
  reliability: reliable
  durability: transient_local
/map:
  reliability: reliable
  durability: transient_local
EOF_QOS
ros2 bag record -o "$run_dir/bag" --qos-profile-overrides-path "$run_dir/record-qos.yaml" \
  --topics /scan /odom /tf /tf_static /map /physical/encoders /diagnostics /rosout
```

Launch Foxglove in another terminal.

```bash
ros2 launch foxglove_bridge foxglove_bridge_launch.xml
hostname -I
```

Connect to `ws://<PI-IP>:8765`. Add a 3D panel in 2D/top-down mode with
fixed and display frames both set to `map`. Enable `/map`, `/scan`,
`/odom`, and transform axes for `odom`, `base_link`, and `laser`.
A second 3D panel fixed to `odom` with `/scan` and `/odom` helps isolate
local drift. Use a Raw Messages panel on `/physical/encoders` and
`/diagnostics`, and a Plot panel for `/odom.pose.pose.position.x` and
`/odom.pose.pose.position.y`. [Foxglove 3D panel documentation](https://docs.foxglove.dev/docs/visualization/panels/3d)

Start at a tape mark with a known heading and two visible walls. Hold still
until the first map arrives. Push slowly and straight along a measured wall,
pause, make a gentle turn, then complete a short loop back to the start and
original heading. Keep both drive wheels on the floor and avoid sideways
dragging. Note the wall distance, start heading, and times of turns and pauses
in `notes.txt` in the run directory.

- **Map artifacts.** Look for persistent doubled walls, bent straight walls,
  or a large pose jump on the return pass. Compare the current scan against
  the existing wall outline while stationary.
- **TF or timing.** Repeated missing transforms, extrapolation, frozen or
  disappearing scans, or stopped TF timestamps merit checking all three
  edges and the launch log. If the scan appears in `odom` while it disappears
  in `map`, inspect `map -> odom` and scan stamps.
- **Odometry.** Compare the tape-marked distance and angle against the
  `odom` pose independently of SLAM. Systematic scale error on a straight leg
  points to effective wheel radius. Repeatable yaw-scale error points to
  effective track width. Check for slip before adjusting either.
- **LiDAR alignment.** With the rover stationary and facing a known flat wall,
  view the scan in `base_link` and check that a target placed directly ahead
  appears along +x. A repeatable offset at different poses warrants checking
  the mount transform and physical alignment.

At the finish, keep the rover still for a few seconds. Ctrl-C the recorder
first and wait for it to close, then stop the launch and Foxglove with Ctrl-C.
Verify that the bag contains scans, odometry, both TF topics, and map messages.

```bash
ros2 bag info "$HOME/rover-runs/physical-slam/run-01/bag"
```

Retain the entire bag directory with the launch log, ROS logs, parameters,
and notes. Keep `restamp_tf: false` for this baseline.

### First controlled powered Nav2 test

The team provisionally validated hand-pushed physical SLAM. Keep its live
sensor and TF setup and `restamp_tf: false`. Keep the frontier explorer off.
The temporary centered footprint is 0.40 × 0.40 m with 0.02 m padding.
With the rover unpowered, check that the tire and rigid protrusion envelope
fits inside the unpadded square. Measure the final footprint later.

The host and Nav2 limit physical validation commands to 0.05 m/s forward and 0.4 rad/s.
The velocity smoother limits reverse to 0.04 m/s. Keep the existing
acceleration limits, Uno 500‰ duty cap, command TTL and link watchdog.
Pololu #4756 is rated at 76 RPM unloaded at 12 V. Actual speed is open-loop
and still needs a floor measurement. [Pololu motor specifications](https://www.pololu.com/product/4756/specs)

#### Establish the raw motor signs with wheels raised

The team verified both raw motor signs are +1. Use this procedure if motor wiring changes or polarity needs to be rechecked. Keep the chassis supported with both
wheels clear and an operator at the motor power disconnect. Stop every
other hardware or Nav2 launch. Use the Pi terminal setup above in each
terminal. Make a disposable **wheels-up-only** config that uses +1 for
both raw motor commands and leaves the repository config disabled.

```bash
bench_cfg="$(mktemp -d)/wheels-up.toml"
sed -e 's/^motors_enabled = false$/motors_enabled = true/' \
    -e 's/^left_motor_sign .*/left_motor_sign = 1/' \
    -e 's/^right_motor_sign .*/right_motor_sign = 1/' \
    config/robot.toml > "$bench_cfg"
ros2 launch robot_bringup physical_hardware.launch.py config_path:="$bench_cfg" enable_motion:=true
```

Run these in a second terminal. The opposite angular components isolate one
wheel at the measured track width. Observe the powered wheel during the
half-second pulse. Call STOP after each test. If the wheel barely moves,
leave its sign unresolved until you can verify its direction on the stand.

```bash
ros2 service call /physical_base/prepare_motion std_srvs/srv/Trigger '{}'
ros2 topic pub --times 5 -r 10 /cmd_vel geometry_msgs/msg/TwistStamped \
  '{header: {stamp: now, frame_id: base_link}, twist: {linear: {x: 0.025}, angular: {z: -0.14335}}}'
ros2 service call /physical_base/stop std_srvs/srv/Trigger '{}'

ros2 service call /physical_base/prepare_motion std_srvs/srv/Trigger '{}'
ros2 topic pub --times 5 -r 10 /cmd_vel geometry_msgs/msg/TwistStamped \
  '{header: {stamp: now, frame_id: base_link}, twist: {linear: {x: 0.025}, angular: {z: 0.14335}}}'
ros2 service call /physical_base/stop std_srvs/srv/Trigger '{}'
```

The first pulse checks the left wheel and the second checks the right.
Record +1 if that wheel turned physically forward, otherwise −1 if it
turned backward. Verify the corrected signs give two physically forward
wheels and positive normalized encoder motion on the stand. Verify STOP
and the DISARMED diagnostic. End the wheels-up launch with Ctrl-C.

#### Deliberately enable the floor-test config

Use a separate local file and leave the tracked config disabled. Rebuild `robot_base_bridge` and
`robot_bringup` and source the updated workspace after switching commits.

```bash
floor_cfg="$HOME/.config/ee403w/robot-powered-nav.toml"
mkdir -p "$(dirname "$floor_cfg")"
sed 's/^motors_enabled = false$/motors_enabled = true/' config/robot.toml > "$floor_cfg"
ros2 launch robot_bringup physical_nav.launch.py config_path:="$floor_cfg" \
  enable_motion:=true manual_slam_validated:=true
```

Before sending a goal, check live SLAM, pose, costmaps, and the command path.
In navigation mode only the collision monitor should publish `/cmd_vel`.
Inspect the `geometry_msgs/msg/TwistStamped` endpoint and verify no
simulator, raw command publisher, or explorer is running.

```bash
ros2 lifecycle get /collision_monitor
ros2 topic info /cmd_vel --verbose
ros2 param get /local_costmap/local_costmap footprint
ros2 param get /global_costmap/global_costmap footprint
ros2 param get /local_costmap/local_costmap footprint_padding
ros2 param get /global_costmap/global_costmap footprint_padding
ros2 topic hz /scan
ros2 topic hz /odom
ros2 topic hz /map
ros2 run tf2_ros tf2_echo map base_link
```

#### Test A — straight goal and STOP

On clear open floor, use the current `map -> base_link` pose to choose
a goal 0.5 m directly ahead. For current `(x, y, yaw)`, use goal
`(x + 0.5 cos(yaw), y + 0.5 sin(yaw))` and keep the current heading.
The example below applies only when the measured start is near
`(0, 0, 0)`. Prepare at rest, then send the goal.

```bash
ros2 service call /physical_base/prepare_motion std_srvs/srv/Trigger '{}'
ros2 action send_goal /navigate_to_pose nav2_msgs/action/NavigateToPose \
  '{pose: {header: {frame_id: map}, pose: {position: {x: 0.5, y: 0.0}, orientation: {w: 1.0}}}}' --feedback
```

Verify physical forward movement, increasing odometry x from an
odom-aligned start, and slow controlled travel. Keep this STOP call
ready in a separate terminal. Stop immediately if direction, speed,
or clearance is wrong.

```bash
ros2 service call /physical_base/stop std_srvs/srv/Trigger '{}'
```

#### Test B — obstacle avoidance

Use a large stationary box that intersects the scan plane, with ample
clearance on both sides. Place the goal beyond it. Before preparing, confirm
the box appears on `/scan` and in the local and global costmaps. Confirm
the collision monitor is active. Prepare and send the goal only with an
operator at the physical stop. Watch `/plan` for a route around the box
and keep the rover clear of it. Live SLAM should continue updating. A
fresh collision-monitor zero keeps the rover stationary within the active
session. A later fresh, safe nonzero command can resume the same goal.
Call the STOP service when you need to prevent resumption.

#### Test C — stop and no resume

During controlled slow motion call `/physical_base/stop`. Verify the
rover stops promptly, the service confirms DISARM, and
`/physical/encoders` shows DISARMED with zero duty. Verify it stays
stopped even if Nav2 still has a goal. Cancel the old goal with Ctrl-C
in the `ros2 action send_goal` terminal before deliberately preparing
again. Fresh zero commands hold a manual session at zero duty. Stale or invalid input ends that manual session. Use the
physical motor power disconnect if the service is unavailable. Leave USB
connected during the first floor test.

#### Foxglove

Launch `ros2 launch foxglove_bridge foxglove_bridge_launch.xml` and connect
to `ws://<PI-IP>:8765`. Set the 3D panel to top-down with fixed frame
`map`. Enable `/map`, `/scan`, `/odom`, TF, `/plan`, and
`/local_costmap/costmap` and `/global_costmap/costmap`. The corresponding
`/local_costmap/published_footprint` and `/global_costmap/published_footprint`
show the envelopes. Use a second panel for costmaps if overlays obscure
the map. Add Raw Messages panels for `/collision_monitor_state`,
`/physical/encoders`, and `/diagnostics`. Physical Regulated Pure Pursuit
also publishes `/received_global_plan`, `/lookahead_point`, and
`/lookahead_collision_arc`.


### First powered autonomous mapping run

Run from the sourced Pi workspace with the checked-out physical integration
branch. Check the temporary 0.40 m square against the rover, clear the run
area, and keep an operator by the motor power disconnect. Start in an
unknown room with a clear view of the surroundings. The launch starts live
physical SLAM and Nav2, and its explorer sends goals through Nav2 and the
collision monitor. Its frontier clearance is derived from the footprint and
padding, approximately 0.303 m. The explorer prepares each goal through the
base service, so no manual preparation call is needed.

Generate a separate local config from the Pi's actual hardware config.
If you use a different site-specific config, use its path for `source_cfg`.
Confirm the first command shows the actual Uno and C1 by-id paths. The
diff should show only `motors_enabled` changing.

```bash
source_cfg="$LIDAR_ROBOT_ROOT/config/robot.toml"
powered_cfg="$HOME/.config/ee403w/robot-autonomous.toml"
grep -E '^(arduino_port|lidar_port|left_motor_sign|right_motor_sign)[[:space:]]*=' "$source_cfg"
mkdir -p "$(dirname "$powered_cfg")"
sed 's/^motors_enabled = false$/motors_enabled = true/' "$source_cfg" > "$powered_cfg"
diff -u "$source_cfg" "$powered_cfg"
```

Terminal 1 starts powered autonomous exploration. Omitting the three
opt-ins instead launches physical preview with motors disabled.

```bash
ros2 launch robot_bringup physical_explore.launch.py \
  config_path:="$HOME/.config/ee403w/robot-autonomous.toml" \
  enable_motion:=true manual_slam_validated:=true autonomous:=true
```

Expect `uno-1.1` capability `03`, DISARMED startup, the real C1 scan,
and `Waiting for physical readiness` as the graph starts. Once the
sensor/TF chain and SLAM map qualify, expect
`Physical scan, odom and SLAM TF ready; activating Nav2`. Frontier
processing starts only when `Physical graph ready` reports scan, odom,
both local edges, SLAM map and TF, and Nav2 active.

For each frontier expect `Path validated`, `Physical motion prepared
for frontier goal`, and then `Autonomous navigation goal accepted`.
Preparation failure suppresses the frontier and sends no goal. A fresh
zero during motion should show zero applied duty and an active, ARMED
session. Nav2 can continue the same goal after a pause with fresh nonzero
commands. Stale or invalid input still disarms. An operator STOP or
watchdog hold blocks autonomous preparation.

Before another run, check that both costmaps still report 0.35 m inflation
and only the collision monitor publishes `/cmd_vel`.

```bash
ros2 param get /local_costmap/local_costmap inflation_layer.inflation_radius
ros2 param get /global_costmap/global_costmap inflation_layer.inflation_radius
ros2 topic info /cmd_vel --verbose
```

Terminal 2 is the emergency STOP. Keep the command ready before launch.

```bash
ros2 service call /physical_base/stop std_srvs/srv/Trigger '{}'
```

Terminal 3 starts Foxglove.

```bash
ros2 launch foxglove_bridge foxglove_bridge_launch.xml
```

Open a 3D panel fixed to `map` in top-down mode. Enable `/map`, `/scan`,
TF, `/plan`, `/exploration/markers`, `/exploration/goal_preview`,
`/local_costmap/costmap`, `/global_costmap/costmap`,
`/local_costmap/published_footprint`, and `/global_costmap/published_footprint`.
Use Raw Messages for `/collision_monitor_state`, `/physical/encoders`,
`/diagnostics`, and `/exploration/complete`.

Run monitoring commands individually in sourced terminals.

```bash
ros2 topic echo /exploration/complete --qos-durability transient_local
ros2 topic echo /physical/encoders
ros2 topic echo /collision_monitor_state
ros2 topic echo /diagnostics
ros2 topic echo /map --once --field header --qos-durability transient_local
ros2 topic echo /plan --once --field header
```

At autonomous completion expect `Physical STOP/DISARM confirmed` before
`EXPLORATION COMPLETE` and a true completion message. Confirm zero duty
and DISARMED in the base diagnostics. If a shutdown interrupts ROS service
delivery, the physical launch also shuts down the base, which sends
best-effort STOP/DISARM on close. The Uno remains the independent backstop.

#### Runtime readiness and frontier timing

The powered launch starts a separate `physical_readiness` process so
frontier computation cannot delay its sensor and TF callbacks. During a
short readiness gap after path validation, expect
`Keeping validated frontier while waiting for physical readiness`.
A fresh healthy snapshot lets the explorer prepare the same goal. If
health remains unavailable for three seconds, the explorer logs the
specific blockers and returns to search after settling. It does not
suppress that frontier. Readiness lost after preparation causes
STOP/DISARM before another preparation. The operator STOP hold stays in
effect until an operator deliberately clears it.

Record both timing streams during the same trial. The evaluation topic
reports the full callback plus occupancy-grid conversion,
`find_frontier_clusters`, `rank_frontiers`, and marker generation/publication
when those stages run. Compare their ROS timestamps with the independent
readiness snapshots before attributing a future stall to sensor loss.

```bash
ros2 topic echo /physical/frontier_timing --field data
ros2 topic echo /physical/timing --field data
```

#### Physical startup timing and load

Run the following in separate sourced terminals. Start these immediately
after launch so the capture includes the time before Nav2 activates and
the full-load navigation phase.

```bash
ros2 topic echo /physical/timing --field data
ros2 topic echo /scan --once --field header --qos-reliability best_effort
ros2 topic echo /odom --once --field header
ros2 run tf2_ros tf2_echo odom base_link
ros2 run tf2_ros tf2_echo base_link laser
ros2 run tf2_ros tf2_echo map odom
ros2 run tf2_ros tf2_echo map base_link
ros2 service call /lifecycle_manager_physical_navigation/is_active std_srvs/srv/Trigger '{}'
```

`map -> base_link` is the composed result. The static laser mount may
show stamp zero for a latest lookup and is valid at all times. The
timing topic gives raw ROS-now, scan, odom and TF stamps, message age at
receipt, last receipt intervals, the driver-reported `scan_time`, and
TF lookup success or errors at the exact scan stamp. Positive
`latest_dynamic_tf_minus_scan_s` means the latest dynamic TF is newer
than the scan. A newer latest stamp is harmless if the scan-time lookup
succeeds. An out-the-back error distinguishes a stamp older than the
retained history from a still-disconnected tree.

Capture CPU and load alongside the timing stream.

```bash
run_dir="$HOME/rover-runs/physical-tf-rerun"
mkdir -p "$run_dir"
top -b -d 1 -w 160 > "$run_dir/cpu.txt"
# In another sourced terminal
ros2 topic echo /physical/timing --field data | tee "$run_dir/timing.txt"
```

Set `run_dir` in both terminals. Compare `driver_scan_time_s`,
`message_age_at_receipt_s`, and `receipt_period_s` before activation and
while driving, along with CPU usage and the TF errors. In the pinned C1
driver, `scan_time` is the elapsed blocking acquisition interval and the
header is the call's start time. The scan age alone does not measure CPU
overload. If the local scan-time lookup fails, resolve that first. If it
stays healthy while outgoing `map -> odom` consistently lags under full
load, use that evidence to evaluate a physical-only SLAM restamp trial.
The current rerun retains `restamp_tf: false` and the original scan stamps.


#### Physical load retry after scan-age stops

The powered launch uses physical Regulated Pure Pursuit at a 10 Hz target,
a planar local ObstacleLayer, and a finite 0.75 s Collision Monitor scan-age
limit at both the monitor and source. RPP collision checking runs in addition
to the downstream footprint approach monitor. The physical speed limits,
smoother acceleration limits, footprint, and SLAM settings carry over.

Install the Jazzy controller plugin before the retry if needed.

```bash
sudo apt install ros-jazzy-nav2-regulated-pure-pursuit-controller
```

Use the same autonomous launch and local powered TOML. In separate sourced
terminals verify the live configuration and monitor navigation.

```bash
ros2 param get /controller_server FollowPath.plugin
ros2 param get /local_costmap/local_costmap plugins
ros2 param get /collision_monitor source_timeout
ros2 param get /collision_monitor scan.source_timeout
ros2 topic info /cmd_vel --verbose
ros2 topic hz /scan
ros2 topic hz /cmd_vel_nav
ros2 topic echo /physical/encoders --field data
ros2 topic echo /physical/base_fault --qos-durability transient_local
```

Read the controller rate while a goal is driving. Continue capturing
`/physical/timing` and the Nav2 logs. Compare measured source age with
0.75 s and check that control stays near 10 Hz without sustained misses.
The base diagnostics report latest and maximum serial write and request
elapsed times, and the latest error. A hard fault logs
`PHYSICAL BASE FAULT - RESTART REQUIRED` and stops exploration attempts.
Inspect the fault and restart the launch deliberately. There is no
automatic reconnect or rearm.


#### Autonomous goal lease during Nav2 recovery

Use the same full autonomous launch. Each prepared frontier gets a
unique lease, renewed by the explorer at 5 Hz through the outer
`NavigateToPose` action. There is no manual preparation call during
an autonomous run.

During an internal pause or recovery, stale or absent velocity commands
should produce zero duty while a valid lease keeps an active Uno ARMED.
A fresh command from the collision monitor can resume the same goal,
including Spin and BackUp. The base never resends the last nonzero
command through a gap. Invalid input, hard faults, operator STOP, and
lease expiry still revoke and disarm. Lease expiry after two seconds
without a matching heartbeat latches the operator hold.

On an outer goal success, abort, or cancel, expect
`Autonomous goal revoked; STOP/DISARM confirmed` before settling or
suppressing that frontier. An unconfirmed revocation is terminal for
the exploration run. Operator STOP remains available at any time.

```bash
ros2 topic echo /physical/encoders --field data
ros2 service call /physical_base/stop std_srvs/srv/Trigger '{}'
```

Compare `last_cmd_age_ms`, `last_cmd_linear`, `last_cmd_angular`,
`zero_due_to_stale_cmd`, `autonomous_lease_active`, `autonomous_lease_age_ms`,
and `session_revoke_reason` with `mcu_status`. A fresh collision-monitor
zero shows zero duty with `zero_due_to_stale_cmd: false`. A command gap
inside a valid lease shows zero duty with `zero_due_to_stale_cmd: true`.
The Pi write-timeout, collision monitor and controller settings carry over.

### Verify physical collision envelopes before powered autonomy

The physical profile checks `VelocityPolygonHardStop`,
`VelocityPolygonSlow`, `VelocityPolygonSlowReverse`, and
`FootprintApproach` in that order. HardStop zeroes all velocity at one
valid return. Slowdown also uses one return. It passes 20% in forward,
rotation, stopped and fallback ranges, and 80% in the reverse range.
The zones follow the incoming command, including when the rover is
stationary and requesting escape. They use the first inclusive match
in the table. Distances are in
metres relative to `base_link`. Command ranges are in m/s and rad/s.

| First match | Linear x | Angular z | HardStop x, y | SlowZone x, y |
|---|---|---|---|---|
| rotate_left | ±0.0005 | +0.001 to +0.4 | both ±0.45 | both ±0.55 |
| rotate_right | ±0.0005 | −0.4 to −0.001 | both ±0.45 | both ±0.55 |
| forward | +0.0005 to +0.05 | ±0.4 | x −0.24 to +0.45, y ±0.40 | x −0.24 to +0.65, y ±0.50 |
| backward | −0.04 to −0.0005 | ±0.4 | x −0.45 to +0.24, y ±0.40 | x −0.65 to +0.24, y ±0.50 |
| stopped | ±0.0005 | ±0.001 | both ±0.35 | both ±0.45 |
| fallback | ±1.0 | ±3.2 | both ±0.45 | both ±0.65 |

The ±0.45 m rotation stop envelope covers the padded footprint's
approximately 0.311 m corner radius. The broad fallback retains that
rotation envelope for unexpected inputs within its ranges. The forward cap is 0.05 m/s with a
0.4 rad/s angular limit. A front obstacle at +0.39 m blocks a
forward command. The same points are outside both backward zones. A
rear obstacle at −0.39 m behaves symmetrically for straight forward
escape. FootprintApproach can still constrain movement along a predicted
collision trajectory, and Nav2's backup behavior can independently reject
a move against its costmap. If there is no safe escape, staying stopped is
correct. FootprintApproach remains active at a 2.0 s horizon, 0.05 s steps,
and three points. The C1 scan timeout stays 0.75 s and RPP collision checks
remain enabled. [Nav2 Jazzy Collision Monitor](https://docs.nav2.org/jazzy/configuration_and_development/configuration_guide/core_servers/collision_monitor/configuring_collision_monitor_node/)

#### Measure the envelope

With the rover stationary, project the axle midpoint (`base_link` x/y
origin) onto the floor. Measure maximum forward and rear extent from
that origin and maximum left and right extent from the centerline.
Include the outside of the tires, mounts, rigid protrusions, and wiring.
Record all four measurements separately. Check that the provisional
0.40 × 0.40 m footprint is still provisional. The larger envelopes apply
for this iteration without assuming those chassis extents are exact.
Each translation stop extends to 0.45 m in the commanded direction,
0.40 m laterally, and 0.24 m on the trailing face. Use the measurement
to verify the footprint and resize the envelopes if the physical outline
exceeds their assumptions. Include the measured padded corner sweep
when updating rotation protection.

The C1 sees only returns in its scan plane, about 0.127 m above the
floor. Low furniture bases, shoes, cables, and some angled or reflective
surfaces may return too few usable points or none at all. The software
zones act on scan points and cannot make those objects visible. Use
test obstacles that clearly cross the scan plane. A bumper, low-mounted
ranging, or depth sensing would be needed to cover obstacles outside
the plane.

#### Check visualization and velocity output with motor power disconnected

Stop any autonomous launch. Disconnect motor power and use the Pi
terminal setup above. Start physical Nav2 with the tracked or a
motor-disabled Pi config and leave all goal clients idle.

```bash
ros2 launch robot_bringup physical_nav.launch.py enable_motion:=false
```

In separate sourced terminals, start Foxglove and verify the monitor is
active and the base has no velocity subscriber.

```bash
ros2 launch foxglove_bridge foxglove_bridge_launch.xml
ros2 lifecycle get /collision_monitor
ros2 param get /physical_base enable_motion
ros2 topic info /cmd_vel --verbose
```

Connect Foxglove to `ws://<PI-IP>:8765`. In a top-down 3D panel, set the
fixed frame to `map` once the SLAM map exists. Enable `/scan`,
`/local_costmap/costmap`, `/local_costmap/published_footprint`,
`/physical_hard_stop`, `/physical_slow_zone`, `/physical_reverse_slow_zone`,
and the `base_link` TF axes.
The zones are `PolygonStamped` topics and their shapes switch with the
input command. Jazzy can skip updating the lower-priority SlowZone while
the HardStop is active. Inspect it separately from a clear position.
Confirm that visible laser points
line up with the placed box, the costmap footprint encloses the measured
chassis, and both zones extend beyond it. [Foxglove 3D panel](https://docs.foxglove.dev/docs/visualization/panels/3d)

With motor power still disconnected and no navigation goal active, send a
short test stream to the Collision Monitor input. Observe its output in
other sourced terminals. Use this test publisher only in the unpowered
verification launch.

```bash
ros2 topic echo /cmd_vel --field twist
ros2 topic echo /collision_monitor_state
ros2 topic pub --times 50 -r 10 /cmd_vel_smoothed geometry_msgs/msg/TwistStamped \
  '{header: {stamp: now, frame_id: base_link}, twist: {linear: {x: 0.05}}}'
```

With clear space, expect 0.05 m/s. Move the **box**, not the rover.
Place it about 0.55 m in front so at least one return enters only the
forward slowdown zone. Expect `VelocityPolygonSlow` and at most
0.010 m/s. Move the box to about 0.39 m in front and expect
`VelocityPolygonHardStop` with zero output. With that box in the same
place and the rear clear, switch the test command to reverse.

```bash
ros2 topic pub --times 50 -r 10 /cmd_vel_smoothed geometry_msgs/msg/TwistStamped \
  '{header: {stamp: now, frame_id: base_link}, twist: {linear: {x: -0.04}}}'
```

Confirm the zones switch, allowing the reverse command away from that
front box. Put the box at about −0.39 m with the front clear and reverse
the experiment. Confirm reverse is zero and forward escape is allowed.
Repeat with a zero-linear, signed angular command and a box in the
rotation envelope. Keep the rover unpowered until the checks pass.
Stop the test publisher and the verification launch before the powered
autonomous launch.

Inspect `ros2 param get /collision_monitor FootprintApproach.min_points`
rather than dumping the whole node's parameters. Jazzy declares optional
legacy `max_points` entries for compatibility. Reading those unset values
through a blanket parameter query can trigger the warning even though
Collision Monitor is using `min_points`.

#### Record the next powered obstacle trial

An existing local powered TOML keeps its old host cap after a Git pull.
On the Pi, update just the cap before using that file.

```bash
powered_cfg="$HOME/.config/ee403w/robot-autonomous.toml"
sed -i -E 's/^max_linear_mps[[:space:]]*=.*/max_linear_mps = 0.05/' "$powered_cfg"
grep -E '^(max_linear_mps|max_angular_rps|motors_enabled|arduino_port|lidar_port)[[:space:]]*=' "$powered_cfg"
```

Verify `max_linear_mps = 0.05` and that both Pi serial paths still match
your working setup. In a separate sourced terminal, record the scan,
requested and final velocities, zone state and outlines, and odometry.

```bash
run_dir="$HOME/rover-runs/collision-$(date +%Y%m%d-%H%M%S)"
mkdir -p "$run_dir"
ros2 bag record -o "$run_dir/bag" --topics \
  /collision_monitor_state /cmd_vel_smoothed /cmd_vel /scan /odom \
  /physical_hard_stop /physical_slow_zone /physical_reverse_slow_zone
```

Check the run for intermittent single returns in the selected polygon
and compare the input to final velocity before any contact. A one-return
threshold prevents release when a two-return scan drops to one. If every
return disappears, the polygon selection still follows velocity and the
stop can clear. `stop_pub_timeout` governs how long zero commands are
published while stopped; it is unchanged and does not provide
obstacle-clear hysteresis.

#### Verify physical BackUp recovery

With the motor supply disconnected, run the synthetic-scan Jazzy
integration suite from the sourced workspace before a powered rerun.

```bash
./scripts/test.sh all
```

The Collision Monitor test uses the real Jazzy smoother and monitor for
the recovery action. It expects a forward stop on a 0.39 m front return,
negative smoothed and final velocity when backing away, −0.020 m/s
final velocity from a −0.025 m/s request at a 0.55 m rear return, and
zero final velocity with a 0.39 m rear return. It also exercises stale scan and missing TF stopping
and the recovery's cancel and no-progress results. It uses synthetic
odometry and has no motor node.

For the powered front-obstacle trial, reuse the working local
`robot-autonomous.toml` with its 0.05 m/s forward cap and verified serial
paths. Position a stationary obstacle that the C1 can see, give the
rover a clear retreat lane, and keep the STOP command available in a
separate sourced terminal. Start the bag recorder before launching.

```bash
run_dir="$HOME/rover-runs/backup-$(date +%Y%m%d-%H%M%S)"
mkdir -p "$run_dir"
printf '%s\n' "$run_dir"
ros2 bag record -o "$run_dir/bag" --topics \
  /cmd_vel_nav /cmd_vel_smoothed /cmd_vel /collision_monitor_state \
  /scan /odom /physical_hard_stop /physical_slow_zone /physical_reverse_slow_zone \
  /physical/encoders \
  /physical/base_fault /tf /tf_static
```

In another sourced terminal, launch and save the console log. Use Bash
and substitute the same run directory printed or selected above.

```bash
set -o pipefail
ros2 launch robot_bringup physical_explore.launch.py \
  config_path:="$HOME/.config/ee403w/robot-autonomous.toml" \
  enable_motion:=true manual_slam_validated:=true autonomous:=true \
  2>&1 | tee "$run_dir/launch.log"
```

Let the accepted navigation goal approach the obstacle. Expect SlowZone
then HardStop while forward velocity is requested. When Nav2 reaches
BackUp, look for `Physical BackUp started through cmd_vel_nav`. Compare
negative commands on `/cmd_vel_nav`, `/cmd_vel_smoothed` and `/cmd_vel`
with measured reverse displacement in `/odom`. An unobstructed retreat
should approach −0.025 m/s after the ramp. To exercise the rear slowdown
on a separate controlled trial, place a stationary target in the C1
plane approximately 0.63 m behind the rover at the expected retreat
start. Keep the rear HardStop envelope clear before motion. Expect
`VelocityPolygonSlowReverse` and approximately −0.020 m/s final velocity
while only that slowdown is active. Check duty in `/physical/encoders`
and confirm both wheels move. This is an actuation trial at about 80‰,
with the loaded breakaway threshold still unmeasured. Depending on the
starting clearance, HardStop may gate the command before 0.15 m.
The recovery sends zero
upstream at 0.15 m of measured retreat, at timeout, or on cancellation,
authorization loss, fault or invalid odometry. If the rear zone blocks
reverse, the final command stays zero and the recovery aborts after
three seconds without at least 0.01 m of reverse progress. Check that
case in the motor-free integration test first. Do not introduce an
obstacle by stepping into the powered rover's path.

Use the STOP service immediately if clearance or telemetry is lost.
End the trial by calling STOP, confirming DISARM, then pressing Ctrl-C
in the launch and rosbag terminals.

```bash
ros2 service call /physical_base/stop std_srvs/srv/Trigger '{}'
ros2 bag info "$run_dir/bag"
```

#### Measure physical exploration responsiveness

The powered physical NavigateToPose tree escalates the first recoverable
FollowPath failure to BackUp, followed by at most one 0.35 rad Spin
with a 3 s allowance if BackUp fails. A successful recovery permits
one replan. The general recovery cycle has no Wait or costmap-only
success branch. Planner-side contextual recovery and the 1 Hz global
replan rate still apply. After an unsuccessful physical goal, the
explorer waits for STOP/DISARM acknowledgement. If odometry is stale
or the goal produced no meaningful axle displacement, it latches
`TRAPPED` and stops dispatching frontiers until an operator inspects
and restarts the launch. This state is distinct from completion. The physical progress checker allows 3 s between
pose changes exceeding 0.02 m or 0.15 rad. The explorer evaluates every
0.5 s, requires two consistent candidate checks and planner validation,
settles for 0.5 s, and suppresses failed goals for 9 s. Completion still
uses five checks at least one second apart.

Add `/physical/frontier_timing`, `/rosout`, and `/plan` to the BackUp bag.
Use each event's source stamp on the Pi ROS clock.

| Interval | Start | End |
|---|---|---|
| Candidate detection to dispatch | `frontier_latched.first_seen_ns` | `navigate_to_pose_sent.ros_now_ns` with the same attempt ID |
| Navigation failure to retreat | Controller's `Failed to make progress` or other FollowPath failure on `/rosout` | `Physical BackUp started` on `/rosout` |
| Recovery to replan/control | `Physical BackUp ended: distance reached` on `/rosout` | First subsequent navigation plan on `/plan` and controller's `Received a goal, begin computing control effort` |
| Outer goal result to next dispatch | `navigate_to_pose_finished.ros_now_ns` | Next `navigate_to_pose_sent.ros_now_ns` |

Confirm at least one genuine obstacle-induced stall with rear clearance.
Measure both the stationary interval and the failure-to-BackUp interval.
Also check the next valid frontier dispatch after a goal result. Keep
the existing speed limits during the trial. The 3 s BackUp no-progress
guard still protects blocked or ineffective reverse attempts.

#### Profile physical frontiers and identify reverse HardStop returns

Use `/physical/frontier_timing` evaluation records for computation time
(`evaluate_s`) and elapsed time between evaluation starts
(`evaluation_interval_s`). Stage timings are in `stages_s` for occupancy
grid preparation, inflation, combined reachability and path distances,
frontier cells and clustering, goal generation, and ranking. Compare
records with actual frontier work, since early exits have empty stages.

For a focused reverse HardStop capture, also record `/scan`, `/tf`,
`/tf_static`, `/physical_hard_stop`, `/physical_reverse_slow_zone`,
the three velocity topics, `/collision_monitor_state` and
`/physical/encoders`. If the Jazzy monitor exposes
`/collision_monitor/collision_points_marker`, include it in a short
capture to record the points the monitor actually transformed into
`base_link`. Align those points with the polygon selected for the same
incoming command. A point reconstructed offline from scan/TF alone
may differ from the point seen by the monitor if timestamp coverage
or callback ordering differs.

#### Audit axle-referenced geometry and record a contact investigation

Use the driven axle midpoint projected onto the floor as the origin for
measurements. Positive x points forward and positive y points left. Mark
the axle midpoint on a top-down outline and record signed x/y bounds of
all rigid parts, both tires at their outer edges, and the caster through
a full swivel. Record wheel diameter and wheel-center spacing. Measure
laser x/y/z and check the scan plane for body occlusion. With propulsion
power disconnected, place one known target at a time in front, behind,
left and right, and compare measured positions to `/scan` transformed
to `base_link`. Repeat with representative low and high obstacles to
identify objects that do not intersect the scan plane. Address any
coverage gap before relying on autonomy in that environment.

The swept-envelope framework is exercised with synthetic footprints.
Runtime still uses the existing Collision Monitor geometry and current
BackUp and Spin commands. Connect clearance-based maneuver selection
only after measuring the envelope and braking bounds and verifying
the monitor uses the same geometry. Keep curved recovery disabled
until its complete swept path has been validated.

Use the same sourced shell setup as physical bringup. For a short
diagnostic capture, prepend `EE403W_PHYSICAL_MOTION_TRACE=1` to the
physical launch command. This publishes `/physical/motion_trace` at
successful encoder polls without adding serial requests. The trace
includes encoder receipt time, sample uptime and counts, odometric
wheel speeds, session and lease state, the latest command stamp/age,
and the raw wire duty for a newly acknowledged DRV in that poll.
A null DRV field means there was no acknowledged DRV in that poll.
The acknowledgement is distinct from a wheel-speed or physical PWM
measurement. Fault logs and the existing STAT diagnostics are still
needed for watchdogs and unacknowledged traffic.

```bash
run_dir="$HOME/rover-runs/axle-contact-audit-01"
mkdir -p "$run_dir"
ros2 bag record -o "$run_dir/bag" --topics \
  /scan /tf /tf_static /odom /plan /rosout /diagnostics \
  /cmd_vel_nav /cmd_vel_smoothed /cmd_vel /collision_monitor_state \
  /collision_monitor/collision_points_marker /physical_hard_stop \
  /physical_slow_zone /physical_reverse_slow_zone /local_costmap/published_footprint \
  /physical/encoders /physical/motion_trace /physical/base_fault \
  /physical/timing /physical/frontier_timing
```

Save publisher endpoint identities with
`ros2 topic info /cmd_vel_nav --verbose` and
`ros2 topic info /cmd_vel --verbose`. Save the launch log alongside
the bag. A short synchronized side or overhead video with scale and
an operator time marker is needed to place physical contact relative
to the scan, velocity and duty chain. Omit tokens and local credentials
from shared artifacts. Track stamp-to-stop and stop-to-wheel-still
separately. Summarize repeated measurements with p50, p95 and p99
alongside sample counts. Compare with a capture without the point
markers to check recorder load.

Progress from motor-disconnected tests to the documented secured,
wheels-up STOP/watchdog checks. Then run supervised loaded calibration
in clear space at the current caps before any obstacle trial. Measure
breakaway in both directions on each wheel, steady wheel speed versus
duty, acceleration, and measured stopping distance. Keep a physical
motor disconnect within reach. Before floor autonomy, use the measured
outline and stopping distances to test the rear/side/rotation swept
envelopes with soft targets, then validate front blockage with clear
retreat, blocked retreat with a safe alternative, and an inescapable
case. Use repeated trials before reviewing speed. An unchanged pose
after a clear or a wait does not establish escape.

#### Diagnose an encoder hold and a stalled physical retreat

Compare the three velocity topics during each `Physical BackUp started`
to `Physical BackUp ended` interval. Record the monitor polygon, raw
encoder deltas, Uno applied duties from `mcu_status`, and signed retreat
from `/odom`. A steady -0.005 m/s final command with stationary encoders
would support testing the loaded drivetrain's minimum starting duty.
A zero final command or alternating zero and reverse calls for
correlating HardStop, invalid-source and authorization events first.

Add `/physical/timing` and `/rosout` to the BackUp capture above. Use
`encoder_request_ms`, `encoder_poll_gap_ms`, `last_odom_age_ms` and their
available maxima in `/physical/encoders` to compare transport delay
with callback gaps. Compare scan-stamp coverage by odom TF separately
from the Collision Monitor lookup. With base-shift correction Jazzy
also requires odom TF at the monitor's command-processing time.
Run the motor-disconnected graph with Foxglove closed first. Repeat
with recording and then Foxglove enabled to isolate load effects.
Preserve the same scan and TF clocks in each run.

An isolated quiet ENC miss logs `ENC reply missed; holding zero until
fresh telemetry`. A successful immediate retry within the original recovery deadline
logs `ENC telemetry recovered; waiting for fresh velocity`. Expect an
odometry gap, then new odometry before new nonzero drive. Two misses,
a late recovery, an unconfirmed STOP, malformed serial data or an
unexpected Uno state require inspection and a deliberate restart.

#### Manual relocation ends the run

Do not pick up, translate, or rotate the rover by hand while autonomous
SLAM/Nav2 is running. Encoder odometry cannot observe a lift or a slide,
and manual relocation can invalidate the map-to-pose relationship. To
relocate, call `/physical_base/stop` and confirm DISARM, stop the
autonomous launch, place the rover at the new starting pose, then restart
physical SLAM and autonomous exploration. If the rover was relocated
before shutdown, exclude data after the relocation from
collision-navigation validation.

### Consolidated geometry deployment calibration

Use one recording directory for the entire campaign. Keep the committed
`safety.motors_enabled = false`. Use the existing local powered configuration
only for the explicitly authorized stages. No Uno reflash is required.

#### Build and verify with motor power disconnected

On the Pi after publishing this branch from the Mac:

```bash
cd ~/ee403w_group5
git switch codex/physical-robot-integration
git pull --ff-only origin codex/physical-robot-integration
source /opt/ros/jazzy/setup.bash
(cd ros2_ws && colcon build --symlink-install)
source ros2_ws/install/setup.bash
export LIDAR_ROBOT_ROOT="$PWD"
export PYTHONPATH="$PWD/src${PYTHONPATH:+:$PYTHONPATH}"
./scripts/test.sh all
git diff --check
export RUN="$HOME/rover-runs/geometry-calibration-01"
mkdir -p "$RUN" "$HOME/.config/ee403w"
git rev-parse HEAD >"$RUN/commit.txt"
```

Use the same ROS environment and `RUN` in each terminal. Require zero test
failures and zero skipped ROS tests on Jazzy. Reuse the 90 mm wheel diameter,
348.8 mm track, nominal 8400 counts/rev and encoder signs +1 left / −1 right.
The three-turn observations were 8348.7 left and 8430.3 right counts/rev in
magnitude. The C1 mount is provisionally (0, 0, 0.127) m with zero yaw. Measure
signed rear/right and front/left limits from the driven-axle midpoint. Include
the tires, hardware protrusions, and the caster at every swivel angle. Record
the actual LiDAR height, minimum detectable obstacle height, and any blind
sectors in `$RUN/notes.md`.

#### Check the four sensor directions, then measure loaded response

Start the unpowered graph:

```bash
ros2 launch robot_bringup physical_hardware.launch.py enable_motion:=false \
  2>&1 | tee "$RUN/hardware.log"
```

In another terminal, verify `base_link -> laser` with
`ros2 run tf2_ros tf2_echo base_link laser`. Place a target in each of the
four cardinal directions in turn and record at least 10 scans at each measured
axle-relative position. For example, **if** the front target is measured at
(0.60, 0.00) m:

```bash
ros2 bag record -o "$RUN/target-front" --topics /scan /tf_static
# Ctrl-C after at least 10 scans, then:
python3 scripts/calibrate_physical.py target "$RUN/target-front" 0.60 0.00
```

Repeat for rear, left, and right with the actual coordinates and unique bag
names. Expect `"passed": true` with at least 90% of scans matching within
4 cm. Check physical occlusion around the swept envelope independently, because
four targets only verify direction and approximate alignment. Hand-turn CCW
and confirm positive odometry yaw. Finish the existing STOP/watchdog bench
checks before connecting motor power. Stop the hardware launch with Ctrl-C.

For loaded tests only, put the rover on the intended surface with a clear
lane, a second operator at the power disconnect, and no exploration or Nav2
goals. Start physical navigation without a deployed geometry profile:

```bash
unset EE403W_VALIDATED_GEOMETRY_FILE
EE403W_PHYSICAL_MOTION_TRACE=1 ros2 launch robot_bringup physical_nav.launch.py \
  config_path:="$HOME/.config/ee403w/robot-autonomous.toml" \
  enable_motion:=true manual_slam_validated:=true 2>&1 | tee "$RUN/loaded.log"
```

Keep `ros2 service call /physical_base/stop std_srvs/srv/Trigger '{}'` ready.
Use a fresh bag per pulse. Start the recorder and wait for subscriptions before
issuing a command from another terminal:

```bash
ros2 bag record -o "$RUN/forward-01" --topics \
  /cmd_vel_nav /cmd_vel_smoothed /cmd_vel /physical/motion_trace \
  /physical/encoders /odom /scan /tf /tf_static /collision_monitor_state /rosout
```

```bash
python3 scripts/calibrate_physical.py command forward 0.025 --seconds 1
# Type AUTHORIZE after checking the lane and the disconnect operator.
# Wait for STOP/DISARM acknowledgement and keep recording another second.
# Stop the recorder with Ctrl-C before analyzing.
python3 scripts/calibrate_physical.py pulse "$RUN/forward-01" forward | tee "$RUN/forward-01.json"
```

Repeat with `reverse`, `left` (CCW), and `right` (CW). Speeds are positive
magnitudes in m/s for translation and rad/s for turns. Begin below the
operating commands and use successive bounded pulses to bracket breakaway
in both directions. Include at least the actual operating commands through
the existing caps (+0.05/−0.04 m/s and ±0.4 rad/s), repeated at the intended
surface, load and battery conditions. Include reverse at 0.020 m/s and turns
at 0.08 rad/s to test the velocities possible after the existing slowdowns.
Use Ctrl-C to cancel a pulse, invoke STOP, or use the physical disconnect.
The CLI requires explicit authorization for each pulse, verifies the final
publisher and monitor state, sends upstream velocities, and invokes
STOP/DISARM when it exits.

Successful pulse JSON includes breakaway wire duty, raw encoder deltas,
signed velocity and yaw rate, wheel imbalance, command-to-ACK and
command-to-motion latencies, stopping distance, and stopping yaw.
The timing is based on sampled encoder feedback; stopping uses the
bag receipt of the first final zero. Note tape-marked travel/yaw as an
independent check. A no-motion pulse records the observed duties as an
error and brackets breakaway. An interrupted command, missing ACK, inconsistent
direction, missing stop tail, unexpected motion, or unconfirmed DISARM fails
that trial. Compare stopping maxima and latency across repeat trials. Inspect
the full bag and monitor state before interpreting a failure as breakaway.

#### Draft, approve and verify one controlled autonomous run

Stop the calibration launch before switching modes. Generate a local draft:

```bash
python3 scripts/calibrate_physical.py draft \
  "$HOME/.config/ee403w/validated-geometry.json" \
  "$RUN"/forward-*.json "$RUN"/reverse-*.json "$RUN"/left-*.json "$RUN"/right-*.json
```

Pass only successful pulse JSON. Answer with the measured axle-relative
extents. The draft includes each observed maximum and prompts for a
conservative bound above it. Include uncertainty for scan/TF age, encoder
sampling, command/smoother delay, and caster and drivetrain variation. Keep
separate CW and CCW bounds. Review the conservative stopping envelopes,
confirm useful loaded motion at the slowed commands, and reference the
trial IDs and benchmark output in `evidence`. The draft defaults every
approval to false. Mark each flag only after its corresponding check passes:
`laser_targets_verified`, `unobstructed_recovery_coverage_verified`,
`loaded_stopping_verified`, `stop_and_watchdogs_verified`,
`motor_free_pipeline_verified`, and finally `deployment_approved`.

Run with the disconnect operator and an unobstructed starting position:

```bash
export EE403W_VALIDATED_GEOMETRY_FILE="$HOME/.config/ee403w/validated-geometry.json"
export EE403W_PHYSICAL_MOTION_TRACE=1
ros2 launch robot_bringup physical_explore.launch.py \
  config_path:="$HOME/.config/ee403w/robot-autonomous.toml" \
  enable_motion:=true manual_slam_validated:=true autonomous:=true \
  2>&1 | tee "$RUN/autonomous.log"
```

Start a recorder before launching autonomous mode, using the same ROS
domain, and stop it after acknowledged STOP/DISARM:

```bash
ros2 bag record -o "$RUN/autonomous" --topics \
  /scan /tf /tf_static /map /odom /plan /local_plan \
  /local_costmap/published_footprint /global_costmap/published_footprint \
  /cmd_vel_nav /cmd_vel_smoothed /cmd_vel /collision_monitor_state /physical_hard_stop \
  /physical/encoders /physical/timing /physical/motion_trace /physical/base_fault /rosout
```

Check the published padded footprint against the physical outline. Require
a clear aisle detour without HardStop, then demonstrate one front-obstacle
escape, a bounded shorter retreat, and each feasible signed turn. Require
measured displacement or yaw, a zero command at the bound, and one prompt
replan after a successful maneuver. Place the test obstacles while stopped.
With a blocked rear and no safe turn, require TRAPPED, acknowledged
STOP/DISARM, and no redispatch. Repeat the rear-right cluster and the
near-centred return at roughly (−0.2422, +0.0042) m. For the cluster,
the recorded returns span approximately x −0.26 to −0.21 m and
y −0.37 to −0.35 m in the axle frame. A return within a
legacy HardStop remains protected. The new polygons are the rectangular
union of the legacy and measured stopping envelopes. Keep those results
as evidence if a future measured envelope revision is needed. Abort on
contact, unexpected heading, source/TF loss, repeated recovery, or a missing
STOP acknowledgement. Preserve the bags, launch logs, commit, and notes
together. Do not raise the speed caps based on this run.
