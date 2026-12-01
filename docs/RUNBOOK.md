# Simulation and Foxglove Runbook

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
finish resetting, then send the frames below. HELLO reports capability
`01` and DISARMED. STAT reports DISARMED, both duties and TTL at zero, and
fault NONE immediately after reset.

```text
$HELLO,1*5F
$STAT,2*0C
```

The sketch counts both quadrature encoders locally. The Pololu 37D 131:1
gearing is nominally 131.25:1, giving 8,400 counts per gearbox output
revolution with all four edges counted. Verify polarity and counts on the
bench before configuring odometry. [Pololu motor specifications](https://www.pololu.com/product/4756/specs)

Keep `safety.motors_enabled = false` throughout this integration. The next
hardware check is a wheels-up bench test of direction, duty, TTL, link loss,
and explicit re-arming while observing PWM.
