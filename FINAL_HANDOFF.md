# Final handoff

| Item | Final reference |
| --- | --- |
| Physically tested functional commit | `7ce50a0cbd17b10319ab492058e63a3c44c7e4a9` |
| Final main release commit | [Release commit on main](https://github.com/tianluliu/ee403w_group5/commit/v1.0.0-final-demo) |
| Annotated release tag | `v1.0.0-final-demo` |
| Release | [GitHub release](https://github.com/tianluliu/ee403w_group5/releases/tag/v1.0.0-final-demo) |

The final main commit for this delivery is the annotated tag's commit
target. Resolve its full SHA with
`git rev-parse 'v1.0.0-final-demo^{commit}'`. The Pi was left on the
physically tested commit; documentation and release preparation
did not require a robot update.

## Requirements and files

- Raspberry Pi 4 Model B Rev 1.4, Ubuntu 24.04 ARM64, ROS 2 Jazzy,
  `vcgencmd`, SLAM Toolbox, Nav2 safety components and map saver,
  Foxglove Bridge, and the [pinned C1 driver](ros2_ws/dependencies.repos).
- RPLIDAR C1, Uno with `uno-1.1` capability `03`, Cytron MDD10A,
  two encoder gearmotors, caster, and a physical motor-power disconnect.
- Mac with Python 3.11 or later and Tk, OpenSSH, and Foxglove Studio.
- [Firmware](firmware/rover_uno/rover_uno.ino), [protocol and ROS interfaces](docs/interfaces.md),
  [startup guide](FINAL_DEMO.md), and [calibration snapshots and restoration](docs/final-calibration/README.md).
- Live Pi files remain in `~/.config/ee403w/`. The powered launch
  uses `robot-feedback-powered.toml` and `validated-geometry-v5.json`.
  The preview uses `robot-feedback-preview.toml`.

## Verification

**Physical acceptance.** The operator confirmed the final commit on the
deployed Pi after the link-hold fix and reported successful manual
operation. The physical campaign demonstrated WASD driving, supervised
obstacle advisories, collision-protected operation, encoder odometry,
live SLAM, Foxglove, acknowledged STOP/DISARM, and GUI export of PGM,
YAML, and PNG. Read-only finalization checks verified the deployed SHA
and recovered the calibration values. There was no new powered test
during release preparation.

**Software verification.** The functional checkpoint passed 523 unit
tests on the Mac and ARM Ubuntu with Jazzy and 20 integration tests on
ARM Jazzy. Targeted tests injected delayed replies, connection loss,
and stationary heartbeats. The simulated full stack held zero through
a 240 ms gap and disarmed on sustained loss. Those timing results came
from software fixtures. The Mac unit suite was repeated during
release preparation.

**Historical scope.** Autonomous frontier selection, Nav2, recovery,
and simulation work remain in the code and Git history. The accepted
physical project is manual rover control and live mapping. No
autonomous exploration or higher-speed physical profile was accepted.

## Limits and recovery

- The supply has intermittently shown undervoltage. If power becomes
  unstable or the red power LED goes out, stop, disconnect motor power,
  and use the hand-pushed mapping preview. The powered launch inhibits
  motion if its current power check cannot be trusted.
- Supervised mode depends on the operator and spotter for obstacle
  avoidance. Use protected mode when automatic obstacle limits are
  required.
- Short SSH stalls can hold the rover at zero. The 150 ms movement
  freshness limit remains independent of the bounded link watchdog.
  A sustained fault requires deliberate reauthorization.
- Wheels can slip and the map depends on scan overlap and encoder
  odometry. Use the accepted V5 caps. This release has no approved
  higher-speed configuration.

If the controller loses focus or reports a fault, release all keys and
confirm STOP/DISARM. If STOP is unconfirmed, use the physical cutoff.
Check power with `vcgencmd get_throttled`, confirm the device paths with
`ls -l /dev/serial/by-id`, and verify `/scan` and `/odom` in the
motor-disabled preview. Use `ROS_DOMAIN_ID=83` and
`ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST` consistently on the Pi.
For SSH failures, verify `ssh robot@lidarbot.local` and restart the
authenticated SSH master if needed. For map failures, leave SLAM running
and confirm that the Pi can acknowledge DISARM and publish `/map`.

To return to the original tested tree on a Pi after stopping and
disconnecting motor power, preserve local tracked changes first, then
run:

```bash
cd ~/ee403w_hardware_feedback
git status --short
git switch --detach 7ce50a0cbd17b10319ab492058e63a3c44c7e4a9
source /opt/ros/jazzy/setup.bash
(cd ros2_ws && colcon build --symlink-install)
source ros2_ws/install/setup.bash
```

On the Mac, use the same detached commit in
`~/Documents/ee403w_physical_integration` and restart
`python3 scripts/manual_rover.py`. Retain the local Pi calibration.
Use [FINAL_DEMO.md](FINAL_DEMO.md) to restart.
