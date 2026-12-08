# Final demo guide

Keep motor power disconnected during setup. Use supervised mode only
in a segregated area with a spotter at the physical motor-power
disconnect. In that mode, obstacle warnings leave valid held commands
active. The driver steers and brakes.

## 1. Pi setup and launch

From the Mac, connect to the Pi.

```bash
ssh robot@lidarbot.local
```

On a replacement Pi with Ubuntu 24.04 ARM64 and ROS 2 Jazzy already
installed, run the setup below once. The working demonstration Pi
already has the software and local configuration.

```bash
sudo apt update
sudo apt install python3-serial python3-yaml python3-vcstool \
  python3-colcon-common-extensions ros-jazzy-slam-toolbox \
  ros-jazzy-navigation2 ros-jazzy-nav2-bringup ros-jazzy-foxglove-bridge \
  ros-jazzy-tf2-tools libraspberrypi-bin
sudo usermod -aG dialout,video robot

git clone --branch v1.0.0-final-demo \
  https://github.com/tianluliu/ee403w_group5.git ~/ee403w_hardware_feedback
cd ~/ee403w_hardware_feedback
source /opt/ros/jazzy/setup.bash
vcs import ros2_ws/src < ros2_ws/dependencies.repos
(cd ros2_ws && colcon build --symlink-install)
```

Reconnect SSH after changing groups. Restore the three local files and
set the USB paths using the [calibration instructions](docs/final-calibration/README.md).
Keep a working Uno reporting `uno-1.1`, capability `03`, on its existing
firmware.

For each Pi terminal, source the environment:

```bash
cd ~/ee403w_hardware_feedback
source /opt/ros/jazzy/setup.bash
source ros2_ws/install/setup.bash
export LIDAR_ROBOT_ROOT="$PWD" PYTHONPATH="$PWD/src${PYTHONPATH:+:$PYTHONPATH}"
export ROS_DOMAIN_ID=83 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
unset ROS_STATIC_PEERS EE403W_PHYSICAL_MOTION_TRACE
```

Check `vcgencmd get_throttled`. With motor power disconnected, run
the motor-disabled preview:

```bash
ros2 launch robot_bringup physical_manual.launch.py \
  config_path:="$HOME/.config/ee403w/robot-feedback-preview.toml" enable_motion:=false
```

For the powered demo, stop the preview with Ctrl-C and start the launch
below while motor power is still disconnected. Choose `protected` in
place of `supervised` for automatic obstacle stopping.

```bash
export EE403W_WHEEL_FEEDBACK=1
export EE403W_VALIDATED_GEOMETRY_FILE="$HOME/.config/ee403w/validated-geometry-v5.json"
ros2 launch robot_bringup physical_manual.launch.py \
  config_path:="$HOME/.config/ee403w/robot-feedback-powered.toml" \
  enable_motion:=true manual_mode:=supervised
```

## 2. Foxglove

In a second Pi terminal with the same ROS environment:

```bash
ros2 launch foxglove_bridge foxglove_bridge_launch.xml port:=8765 num_threads:=1 \
  'capabilities:=[connectionGraph]' \
  "topic_whitelist:=['^/(map|scan|odom|tf|tf_static)$']" \
  "client_topic_whitelist:=['a^']" "service_whitelist:=['a^']"
```

In Foxglove Studio on the Mac, select a Foxglove WebSocket connection,
enter `ws://lidarbot.local:8765`, and open a 3D panel. Use fixed frame
`map`, top-down view, and enable `/map` and `/scan`. Use `/odom` for
the pose display if desired.

## 3. Mac controller and export

On a new Mac checkout:

```bash
git clone --branch v1.0.0-final-demo \
  https://github.com/tianluliu/ee403w_group5.git ~/Documents/ee403w_physical_integration
python3 -m tkinter
```

If SSH uses a password, open an authenticated connection before starting
the GUI. Use the same hostname in both places.

```bash
mkdir -p ~/.ssh
ssh -M -S ~/.ssh/ee403w-%C -fNT -o ClearAllForwardings=yes robot@lidarbot.local
cd ~/Documents/ee403w_physical_integration
python3 scripts/manual_rover.py
```

Enter `lidarbot.local` and click **Connect**. Confirm the displayed
mode and motor state. With motor power disconnected, verify **Enable
motors**, key release, and **Space**. Then have the spotter reconnect
motor power in the clear demo area and deliberately enable again.

Hold **W** forward, **S** reverse, **A** counterclockwise, or **D**
clockwise. Release requests zero. **Space** and **STOP** request
STOP/DISARM. **Escape** also closes the GUI. Switching focus away
from the controller disarms the rover.

With SLAM still running, click **Save & Download Map**. The Pi must
acknowledge DISARM before export. The default destination is
`~/Downloads/EE403W Maps/`. Each folder contains PGM, YAML, and PNG.
Use **Open Map Folder** to view it.

## 4. Shut down or fall back

Press **Space**, verify DISARM and zero movement, then disconnect
motor power. If STOP is unconfirmed, use the physical cutoff
immediately. With the Pi environment sourced, the independent STOP
command is:

```bash
ros2 service call /physical_base/stop std_srvs/srv/Trigger '{}'
```

Close the GUI. Ctrl-C the rover launch and Foxglove bridge. If you used
the dedicated SSH master, close it from the Mac:

```bash
ssh -S ~/.ssh/ee403w-%C -O exit robot@lidarbot.local
```

For the motor-disabled fallback, leave motor power disconnected, use the
preview command in step 1, and hand-push the rover. The read-only
Foxglove bridge remains available. The Mac can still save the map
through SSH. The preview has no drive-control endpoint.
