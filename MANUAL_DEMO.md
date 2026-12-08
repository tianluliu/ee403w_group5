# Manual rover control and live mapping

The final physical demonstration uses operator steering and live SLAM.
Start with motor power disconnected. Keep a spotter at the physical
motor-power disconnect throughout powered operation. Use the existing
approved V5 profile, corrected 180° LiDAR configuration and Uno firmware.

## 1. Install the manual update

On the Mac, create an incremental bundle from the revision already on
the Pi and transfer it over SSH.

```bash
cd ~/Documents/ee403w_physical_integration
git bundle create ~/ee403w-manual-final.bundle f4b2964c6c5633dc8b41adf305e5dba60b934101..codex/physical-robot-integration
scp ~/ee403w-manual-final.bundle robot@lidarbot.local:~/
```

Use the updated Mac GUI with the updated Pi receiver. On the Pi, stop
previous ROS launches and preserve the local TOMLs and
approved profile in `~/.config/ee403w`. If the tracked worktree has edits,
save them separately before updating.

```bash
cd ~/ee403w_hardware_feedback
git status --short
git bundle verify ~/ee403w-manual-final.bundle
git fetch ~/ee403w-manual-final.bundle refs/heads/codex/physical-robot-integration
git merge --ff-only FETCH_HEAD

source /opt/ros/jazzy/setup.bash
(cd ros2_ws && colcon build --symlink-install --packages-select robot_base_bridge robot_bringup)
source ros2_ws/install/setup.bash
export LIDAR_ROBOT_ROOT="$PWD" PYTHONPATH="$PWD/src${PYTHONPATH:+:$PYTHONPATH}"
export ROS_DOMAIN_ID=83 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
unset ROS_STATIC_PEERS EE403W_PHYSICAL_MOTION_TRACE

./scripts/test.sh unit
python3 -m unittest discover -s tests/ros2_integration -p test_manual_receiver.py -v
vcgencmd get_throttled
```

If `vcgencmd` is missing on Ubuntu ARM64, install `libraspberrypi-bin`
with `sudo apt install libraspberrypi-bin`. The command must work as
`robot`. On this Pi, membership in the `video` group supplies access. Bit 0 means currently undervolted. A set bit 16 records prior
undervoltage and stays visible in the GUI. Current undervoltage or an
observed new event inhibits the current launch. Unavailable power
telemetry also prevents arming. Keep motor power disconnected if
health is uncertain.

Use the same sourced ROS environment in each Pi terminal. The commands
below use your existing preview and powered local files.

## 2. Start with motor-disabled mapping

```bash
ros2 launch robot_bringup physical_manual.launch.py \
  config_path:="$HOME/.config/ee403w/robot-feedback-preview.toml" \
  enable_motion:=false
```

In a second Pi terminal, start the read-only bridge. Keep this terminal
running while switching from preview to the manual stack.

```bash
source /opt/ros/jazzy/setup.bash
export ROS_DOMAIN_ID=83 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
unset ROS_STATIC_PEERS
ros2 launch foxglove_bridge foxglove_bridge_launch.xml port:=8765 num_threads:=1 \
  'capabilities:=[connectionGraph]' \
  "topic_whitelist:=['^/(map|scan|odom|tf|tf_static)$']" \
  "client_topic_whitelist:=['a^']" "service_whitelist:=['a^']"
```

In Foxglove Studio on the Mac, open a Foxglove WebSocket connection to
`ws://lidarbot.local:8765`. Add one **3D** panel. Set the fixed frame to
`map`, set the camera to **Top-down**, and enable `/map` and `/scan`.
Show `/odom` as the pose if desired and leave the TF frames available to
resolve the map and scan. Disable other visualizations. The preview
can be hand-pushed for the entire mapping demonstration with the motors
disconnected. A preview run has no GUI control endpoint.

Before switching, confirm that scans are visible and the map updates.
Stop the preview launch with Ctrl-C. The bridge stays up.

## 3. Start the supervised manual run

With motor power still disconnected, start the authorized manual
stack. Its Uno starts DISARMED. Check the power LED, scan, map, and
encoder diagnostics, then perform the stationary and wheels-clear
checks below before placing the rover on its demonstration floor.

```bash
export EE403W_WHEEL_FEEDBACK=1
export EE403W_VALIDATED_GEOMETRY_FILE="$HOME/.config/ee403w/validated-geometry-v5.json"
unset EE403W_PHYSICAL_MOTION_TRACE
ros2 launch robot_bringup physical_manual.launch.py \
  config_path:="$HOME/.config/ee403w/robot-feedback-powered.toml" \
  enable_motion:=true
```

On the Mac, use a Python with Tk. `python3 -m tkinter` opens a small
verification window. With password-only SSH, start a dedicated
multiplexed connection from Terminal. Type your password there.
SSH keys also work with the GUI. Use the same hostname in both places.

```bash
mkdir -p ~/.ssh
ssh -M -S ~/.ssh/ee403w-%C -fNT -o ClearAllForwardings=yes robot@lidarbot.local
cd ~/Documents/ee403w_physical_integration
python3 scripts/manual_rover.py
```

Enter `lidarbot.local` in the GUI and click **Connect**. For direct IP,
use `172.20.10.2` in both the SSH command and app. The GUI uses the
authenticated SSH session and the Pi operator's private Unix socket.
Keep the GUI focused for driving. Switching to Foxglove stops and
disarms the rover.

1. With motor power still disconnected, confirm that connection alone
   leaves the Uno DISARMED. Click **Enable motors** with all direction
   controls released. It should say Ready after Arduino DISARM is
   acknowledged. Space must still report STOP/DISARM.
2. With a spotter at the cutoff, test the lowest speed and clear
   directions on a short supervised run. Hold **W** forward, **S**
   reverse, **A** counterclockwise or **D** clockwise. Click-and-hold
   buttons do the same. Releasing the control requests zero through
   the existing deceleration limits. The GUI shows the request, actual
   Collision Monitor output, and obstacle slowdown or HardStop. **Space** or the red **STOP**
   button calls the base STOP/DISARM service immediately. **Escape**
   stops and closes the GUI.
3. Verify STOP/DISARM after a brief hold, and again after focusing
   Foxglove or clicking **Disconnect**. After stopping, reconnect and
   enable deliberately if needed. Confirm that a stationary target in
   the forward HardStop envelope prevents forward motion on a low
   command. Place the target while stopped, with a person at the cutoff.
4. For the demo, drive short legs and turn in place with room around the
   rover. Watch the GUI for holds and faults. Low speed requests are
   0.025 m/s forward, 0.020 m/s reverse, and 0.08 rad/s turning. Full
   requests are 0.05 m/s, 0.04 m/s and 0.4 rad/s respectively. The
   outer manual forward/turn slowdown band retains 50% of a request
   and the outer reverse band retains 80%. Full forward slows to
   0.025 m/s. Low forward can still hold below the drive minimum.
   The GUI shows the resulting Collision Monitor output and the active
   obstacle limit. If a forward HardStop holds the rover, try reverse
   only with a clear retreat corridor. The turn envelope can still hold
   either rotation.

If the GUI loses heartbeat, network, or focus, the Pi revokes the
manual session and requests STOP/DISARM. If the red power LED goes out,
undervoltage is reported, or STOP/DISARM is unconfirmed, disconnect
motor power immediately and use the motor-disabled preview instead.

## 4. Stop, save, and shut down

Click **STOP** and wait for DISARM confirmation. The independent Pi
terminal command is available throughout the trial.

```bash
ros2 service call /physical_base/stop std_srvs/srv/Trigger '{}'
```

With the rover stationary and SLAM still running, save the map on the Pi.

```bash
mkdir -p ~/rover-runs
MAP="$HOME/rover-runs/manual-map-$(date +%Y%m%d-%H%M%S)"
ros2 run nav2_map_server map_saver_cli -f "$MAP" --ros-args -p save_map_timeout:=10.0
ls "$MAP".*
```

Expect the occupancy image and map YAML. Disconnect motor power,
close the GUI, then Ctrl-C the rover and Foxglove bridge terminals.
If you started the dedicated Mac SSH connection, close it with
`ssh -S ~/.ssh/ee403w-%C -O exit robot@lidarbot.local`.

## Command and safety path

The Pi publishes freshly stamped commands every 25 ms on a steady
clock. SSH runs in a Mac background thread. It echoes Pi challenges
only while it has recent evidence that Tk is servicing input. The Pi
counts challenge transit and GUI proof age inside the existing 150 ms
budget. The GUI stops on a 75 ms event-loop lapse. Pi command and
watchdog deadlines are unchanged. ROS route queries run on a separate worker from the publisher. A timeout disarms the session.
If SSH remains open, click Enable motors after resolving the reason.
If SSH closes, click Connect, then Enable motors. Both paths require
an explicit new authorization. Key release still sends neutral.
The command path is receiver → velocity smoother → V5 governor
→ Collision Monitor → physical base → Uno. The approved padded
footprint is supplied directly to FootprintApproach. Existing
Collision Monitor source and TF checks remain active. This launch
omits the planner, costmaps, explorer, navigator and recovery servers.

## Verification

The previous calibration pulse checked its 150 ms gap from the same
loop that queried the ROS graph and checked the recorder. The report
establishes a missed upstream deadline. It does not identify the
operation that delayed the loop. The dedicated manual publisher moves
graph checks to a lower cadence and stops on missed deadlines.

The ARM Jazzy smoke test ran both launch modes with simulated laser
scans and a virtual Uno connected to the real physical base node
through a pseudo-terminal. It generated an occupancy map, moved on a
permitted forward request, held both motor duties at zero when a
HardStop return appeared, and confirmed STOP/DISARM. The read-only
Foxglove client received map data with only the five selected topics
advertised. The map saver wrote YAML and PGM files. These results
leave live Pi timing, the SSH connection to that Pi, and supervised
powered operation for the physical demonstration.

The follow-up passed 516 Mac and ARM Jazzy unit tests and 19 Jazzy
integration tests. A 25-second command stream stayed inside the
publisher deadline with injected network jitter and slow graph calls.
The ARM Jazzy full-stack replay confirmed the new forward slowdown,
reverse departure from a front obstruction, both signed turns through
the outer slowdown band, and exact zero for front and rear HardStop.

### Diagnosing a manual interruption

The Pi now logs the specific failure before the STOP/DISARM receipt.
`Pi velocity publisher gap` includes the measured gap and maximum ROS
route-query time. `Manual intent deadline expired` includes the latest
round-trip time and any expired or out-of-order challenge. The GUI and
Pi separately identify event-loop stops, focus loss, operator STOP,
intentional disconnect, unexpected relay EOF, malformed frames, and
socket backpressure. The GUI surfaces SSH exit errors when available.
An EOF alone does not identify a network outage.

The f4b2964 Pi logs recorded two grouped heartbeat/publisher stops,
two grouped protocol/transport errors, three relay EOFs, and separate
obstacle slowdowns and HardStops. Those logs did not record challenge
ages, actual publisher intervals, or transport errors. A later idle
network check saw 11–16 ms ICMP RTT across eight packets. It cannot
attribute earlier interruptions.
