# Manual rover control and live mapping

For a fresh installation or the presentation, start with [FINAL_DEMO.md](FINAL_DEMO.md). The update bundle commands below document a previous deployment.

The final physical demonstration uses operator steering and live SLAM.
Start with motor power disconnected. Keep a spotter at the physical
motor-power disconnect throughout powered operation. Use the existing
approved V5 profile, corrected 180° LiDAR configuration and Uno firmware.

## 1. Install the manual update

On the Mac, create an incremental bundle from the revision already on
the Pi and transfer it over SSH.

```bash
cd ~/Documents/ee403w_physical_integration
git bundle create ~/ee403w-link-hold.bundle 69f74679e4a2f104f79e7eb77647c6a7219e6cec..codex/physical-robot-integration
scp ~/ee403w-link-hold.bundle robot@lidarbot.local:~/
```

Use the updated Mac GUI with the updated Pi receiver. On the Pi, stop
previous ROS launches and preserve the local TOMLs and
approved profile in `~/.config/ee403w`. If the tracked worktree has edits,
save them separately before updating.

```bash
cd ~/ee403w_hardware_feedback
git status --short
git bundle verify ~/ee403w-link-hold.bundle
git fetch ~/ee403w-link-hold.bundle refs/heads/codex/physical-robot-integration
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

## 3. Start protected or supervised manual driving

With motor power still disconnected, start the collision-protected
stack. Its Uno starts DISARMED. Check the power LED, scan, map, and
encoder diagnostics, then perform the stationary and wheels-clear
checks below before placing the rover on its demonstration floor.

```bash
export EE403W_WHEEL_FEEDBACK=1
export EE403W_VALIDATED_GEOMETRY_FILE="$HOME/.config/ee403w/validated-geometry-v5.json"
unset EE403W_PHYSICAL_MOTION_TRACE
ros2 launch robot_bringup physical_manual.launch.py \
  config_path:="$HOME/.config/ee403w/robot-feedback-powered.toml" \
  enable_motion:=true manual_mode:=protected
```

### Select supervised demonstration mode

Use this mode in a segregated demonstration area with a spotter at the
physical motor-power disconnect. The operator steers and stops for
obstacles. **The rover will continue driving on a valid held command
even when an obstacle warning is displayed.** Finish the preview and
stop and disarm any existing manual launch before starting this one.

```bash
export EE403W_WHEEL_FEEDBACK=1
export EE403W_VALIDATED_GEOMETRY_FILE="$HOME/.config/ee403w/validated-geometry-v5.json"
unset EE403W_PHYSICAL_MOTION_TRACE
ros2 launch robot_bringup physical_manual.launch.py \
  config_path:="$HOME/.config/ee403w/robot-feedback-powered.toml" \
  enable_motion:=true manual_mode:=supervised
```

The GUI displays **SUPERVISED · OBSTACLE WARNINGS ONLY** and warns
about valid LiDAR returns within 0.60 m in any direction. Collision
Monitor still stops on invalid scan or TF data. The existing power,
encoder, communication, focus-loss and emergency-stop checks still
apply. To restore obstacle stopping, confirm STOP/DISARM, disconnect
motor power, and restart with `manual_mode:=protected`. Use protected
mode for speed commissioning. Supervised mode accepts only V5 or a
separately approved faster profile.

### Mac controller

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
2. With a spotter at the cutoff, make short holds in a clear area. **W**
   requests 0.05 m/s forward, **S** requests 0.04 m/s reverse, **A**
   requests 0.4 rad/s counterclockwise, and **D** requests 0.4 rad/s
   clockwise. Click-and-hold buttons do the same. Release requests
   zero through the existing deceleration limits and keeps the session
   enabled. **Space** or **STOP** requests immediate STOP/DISARM.
   **Escape** stops and closes the GUI.
3. Verify STOP/DISARM after a brief hold, and again after focusing
   Foxglove or disconnecting. Reauthorize explicitly after either
   stop. With a target placed while stationary, confirm a forward
   HardStop holds the rover in protected mode and reverse is available
   with a clear rear envelope. In supervised mode, verify the warning with
   motor power disconnected. Use the cutoff if stopping is unconfirmed.
4. Drive short legs and turn in place with room around the rover.
   The GUI gives requested and permitted velocity plus obstacle or
   fault status. In protected mode, HardStop and FootprintApproach
   decide whether a direction can move. An obstacle outside those checks no longer
   invokes the outer navigation slowdown. The approved turn envelope
   can still hold either rotation.

A sustained link outage, loss of GUI heartbeat, or loss of focus
revokes the manual session and requests STOP/DISARM. If the red power LED goes out,
undervoltage is reported, or STOP/DISARM is unconfirmed, disconnect
motor power immediately and use the motor-disabled preview instead.

## 4. Save and download the map

Leave the Pi's SLAM launch running. Enter a name in the Mac controller
and click **Save & Download Map**. A timestamped name is prefilled.
Choose a different destination if desired. The default is
`~/Downloads/EE403W Maps/`. The Mac uses an authenticated SSH channel
and the Pi requires a confirmed STOP/DISARM before saving. Each export
has its own folder with the original PGM and YAML and an equivalent
grayscale PNG. **Open Map Folder** opens the last successful export.
Export keeps the motor session disarmed. SLAM and Foxglove can continue
during and after export, including in motor-disabled mapping mode.

The [speed validation and rollback procedure](MANUAL_SPEED_VALIDATION.md)
covers separately gated commissioning. The normal commands above use
the original V5 speeds and geometry.

## 5. Stop and shut down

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
clock. A current Pi challenge and GUI sample are required for motion.
The 150 ms movement-proof limit is unchanged. When that proof expires
during a brief SSH delay, the receiver sends zero through the existing
braking path and keeps the session enabled. Only a fresh GUI sample
from after the hold can resume motion. Neutral heartbeats continue
when no key is pressed. The separate link watchdog expires 350 ms
after the issue time of the last acknowledged challenge. Buffered
replies cannot move that deadline beyond their age. A sustained link
failure, GUI or Pi scheduling failure, focus loss, sensor/encoder
fault, undervoltage, or operator STOP still requires deliberate
reauthorization.

Manual Collision Monitor keeps publishing fresh zero decisions during
neutral or obstacle holds, while there is fresh upstream input.
Its zero-output publication window is one day so Jazzy's old two-second
suppression cannot turn a normal stop into a base command timeout
during the session. Sensor/TF and command freshness deadlines remain
in effect. If SSH remains open after a fault, resolve it and click
Enable motors. If SSH closes, click Connect, then Enable motors.
The command path is receiver → velocity smoother → V5 governor
→ Collision Monitor → physical base → Uno. The approved padded
footprint is supplied directly to FootprintApproach. Existing
Collision Monitor source and TF checks remain active. This launch
omits the planner, costmaps, explorer, navigator and recovery servers.

## Verification

The supervised-mode update passed 523 Mac and ARM Jazzy unit tests
and 20 Jazzy integration tests. In the simulated Jazzy stack, a
0.38 m return produced an advisory while the valid forward command
continued. Reverse and both turns retained their approved V5 caps.
Release held zero and Space acknowledged DISARM. Removing the scan
stream stopped and disarmed despite continued operator heartbeats.
Map export produced PGM, YAML, and PNG while SLAM and the read-only
Foxglove stream kept publishing. Supervised commissioning was refused
before the hardware launch. Powered Pi acceptance remains pending.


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

### Link jitter and recovery

The Pi logs on the prior revision show acknowledged replies near
25 ms and occasional 150–200 ms challenge round trips while the
GUI sample age was usually below 22 ms. The 150 ms authorization
deadline treated those gaps as full link loss. A separate idle
SSH echo probe later measured 49 ms maximum over 320 replies.
The logs do not locate the delay within the transport and
scheduling path.

The updated Pi and Mac scripts separate a zero-speed hold from
disarming the session. An extended pause can still require
**Enable motors**. Run the updated Mac script after deploying
the Pi bundle so both ends use the same link watchdog.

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

### Current WASD update

The deployed e0c063f logs showed a stop 75 ms after its last accepted
reply, with 75 ms round-trip time. The old calculation combined the
age of that proof and the session watchdog. The logs also showed
repeated STOP requests during SSH challenge gaps after confirmed
DISARM. There were no encoder reply misses or encoder gap warnings
in the base log for that run. The base's configured command TTL is
250 ms. The old two-second Collision Monitor zero-output limit can
trigger that timeout even while the receiver is healthy.

The manual launch now keeps only the unchanged HardStop and
FootprintApproach policies. Forward, reverse, and each turn continue
to use their existing protected envelopes. This update leaves
firmware, wheel feedback, power monitoring, and the autonomous
configuration in place.

The 25-second Jazzy streaming regression injected delayed and
duplicate replies while exercising a slow route query. The simulated
full stack retained authorization through a 3.2-second HardStop and
a separate three-second key release, then confirmed emergency
STOP/DISARM. Full forward and both full-speed turns passed in the
former outer slowdown regions. Reverse remained available away from
a front obstacle. Front and rear HardStop both returned exact zero.
SLAM published a map, Foxglove received it, and map export produced
YAML and PGM files. The new revision still needs the supervised Pi
check above.
