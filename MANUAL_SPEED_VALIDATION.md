# Manual driving speed validation

The default launch still uses the approved V5 geometry and 0.05 m/s
forward, 0.04 m/s reverse and 0.4 rad/s turning. The new speed file
contains speed-dependent settings. Keep the approved geometry JSON
and baseline TOML in place. No firmware change or reflash is needed
for these candidates.

| Trial | Forward m/s | Reverse m/s | Turn rad/s |
|---|---:|---:|---:|
| V5 baseline | 0.050 | 0.040 | 0.40 |
| 1 | 0.075 | 0.060 | 0.50 |
| 2 | 0.100 | 0.080 | 0.60 |
| 3 | 0.140 | 0.120 | 0.75 |

Trial 1 is the first supervised target. Trial 3 is a software ceiling,
subject to evidence. The existing loaded V5 model estimates about
645 permille forward at 0.20 m/s before trim. At Trial 3 it estimates
452 forward, 400 reverse and 436 on the higher-duty turning wheel.
The controller may add up to 18 permille, so Trial 3 leaves some
headroom within the 500-permille limit. Actual loaded duty and mapping
quality decide which stage to keep.

## What limits speed

| Stage | Limit or behavior |
|---|---|
| Mac GUI and SSH | WASD sends a direction and input age. It has no speed setting. |
| Pi receiver | Uses the selected profile and separates turns from translation with a neutral interval matched to the unchanged deceleration limits. |
| Local TOML | Must allow the selected linear and angular caps. The higher-speed launch requires the existing 500-permille cap. |
| Velocity smoother | Applies signed profile limits and retains the existing 0.3 m/s² linear and 1 rad/s² angular acceleration/deceleration. Its timeout remains 150 ms. |
| Governor | Retains V5 behavior. A higher-speed session requires single-axis commands, including during a transition. |
| Collision Monitor | Uses profile-specific directional velocity ranges and braking envelopes, the padded footprint, the existing single-return HardStop, FootprintApproach, and source/TF checks. |
| Physical base and wheel feedback | Enforce the signed speed profile and TOML caps. V5’s paired startup logic, encoder checks, stall protection, trim, and PWM scaling remain active. The 150 ms encoder deadline still applies. |
| Bridge and Uno | Carry integer PWM duty, capped at 500 permille. Existing command TTL and hardware link watchdog remain in effect. |

At 10 Hz the Trial 3 translation is about 14 mm per scan and turning
is about 4.3° per scan. These are sampling estimates. Compare actual
scan matching and loop closure before approving any increase.

## HardStop findings

The latest manual Pi log contains 19 HardStop transitions. It records
the action name but no trigger coordinates. No matching raw scan bag
was available on the Pi. Older scans with the calibrated 180° mount
showed no returns inside the padded footprint in 1,478 scans from
recovery-01. In directional-03 there were returns inside it in 49 of
1,019 scans, clustered front-right about 60–75 seconds into that run.
A return inside the footprint can come from an object intruding into
the outline, the rover, the floor, or a misleading reading. This
intermittent cluster does not establish a fixed self return, and it
cannot explain the later manual events. The update leaves scans intact.

The V5 padded body is approximately x = −0.08 to +0.28 m and y = ±0.21 m.
Using its adopted 0.10 m forward and reverse stops, the body sweeps to
+0.38 m forward and −0.18 m reverse. The inherited forward HardStop
covers x = −0.24 to +0.45 m and y = ±0.40 m. Reverse covers x = −0.45
to +0.28 m and y = ±0.40 m. The legacy turn square is ±0.45 m. These
unions can stop a clearance-valid side or rear departure, and a
rectangular turn bound can still cover corners outside the actual
rotation. During commissioning, the inherited bounds stay as a floor
and the reserved speed-specific bounds can make them larger.

After real stopping **and directional clearance** evidence is approved,
the faster launch uses padded straight sweeps and conservative signed
turn bounds computed from the measured stop angles for the four
moving directions. These bounds apply at the profile maximum and stay
fixed through a slowdown or braking transition. The stopped and fallback polygons retain legacy
coverage. FootprintApproach and scan/TF fail-safe stopping remain.
Ordinary obstacle holds publish zero while keeping authorization.

## One staged session

1. Put a spotter at the cutoff and use an open, level test lane with at
   least 2 m of clear runout beyond the planned stopping point and ample
   room for the entire turn. Keep people out of the path. Start with the
   drive wheels clear of the floor for command and STOP checks. The
   commissioning file reserves 0.60 m forward, 0.50 m reverse and
   1.6 rad each way as provisional software envelopes. These are
   test allowances without measured stopping evidence. Use the physical
   exclusion area and spotter throughout.
2. Make a baseline bag at V5, then repeat the same short set at each
   selected trial. Start with a measured straight forward and reverse
   leg, and one marked turn each way. At each cap, repeat loaded release
   and STOP tests in both travel and spin directions. Measure from the
   operator release/trigger through stationary stop. Compare distances
   and yaw using floor marks or video in addition to encoders, which
   cannot detect wheel slip on their own.
3. Complete one repeatable hand-driven room loop with the same wall
   references. Compare straight travel error, heading drift, scan
   alignment, map wall shape and spacing, and closure with V5. Advance
   only with smooth paired tracking, no sustained saturation, no slip
   or growing odometry error, stable power, clean timing, reliable
   STOP/DISARM, and no visible mapping regression.
4. With motor power disconnected, capture scans in open space before
   adding any target. Rotate/reposition the chassis and repeat. A
   repeated beam/range cluster tied to the chassis needs inspection of
   the physical scan plane. A cluster that stays in the room frame
   points to an external object. Record low or near-floor objects
   separately. Place targets while stopped at the front, rear, both
   sides and around the caster swing. Compare the selected polygon
   and transformed returns. Verify zero for targets inside the tested
   braking sweep, and a clear departure or turn for targets outside.
   Do not mask beams to make a hold disappear.
5. Use the worst observed stopping travel or yaw in each direction,
   including release, obstacle stop, and communication loss. For
   intervals outside the measured trigger-to-stop window, add the
   corresponding worst allowed or measured sensor, communication and
   command delay multiplied by peak speed or yaw rate. Add a repeatability
   margin and retain at least the old V5 stop bounds. The profile builds
   the full swept footprint from those four final bounds. Recheck the
   resulting signed polygons with the target set before approval.

With the deployment environment from [MANUAL_DEMO.md](MANUAL_DEMO.md)
sourced on the Pi, create a separate local TOML and copy the Trial 1
file. The command changes only two numeric limits in the copy.

```bash
python3 - <<'PY'
from pathlib import Path
import re
directory = Path.home() / ".config/ee403w"
source = (directory / "robot-feedback-powered.toml").read_text()
for key, value in (("max_linear_mps", "0.14"), ("max_angular_rps", "0.75")):
    source, count = re.subn(rf"(?m)^({key}\s*=\s*)[0-9.]+", rf"\g<1>{value}", source)
    assert count == 1, key
with (directory / "robot-manual-speed.toml").open("x") as sink:
    sink.write(source)
PY
cp -n config/manual_speed_commissioning.json ~/.config/ee403w/manual-speed-trial.json
```

To record evidence, run this in another sourced terminal. Use a fresh
directory for each stage and stop the recorder after DISARM.

```bash
RUN="$HOME/rover-runs/manual-speed-$(date +%Y%m%d-%H%M%S)"
mkdir -p "$RUN"
ros2 bag record -o "$RUN/bag" --topics \
  /scan /tf /tf_static /odom /map /cmd_vel_nav /cmd_vel_smoothed /cmd_vel \
  /physical_hard_stop /collision_monitor_state /physical/encoders \
  /physical/motion_trace /physical/base_fault /rosout
```

Keep `manual_mode:=protected` for the entire commissioning procedure.
The supervised launch refuses unapproved trials. After physical approval,
the approved file can also be used with supervised mode and its segregated
area and spotter requirements.

Run the original manual launch without extra arguments for the V5
baseline. For each higher stage, stop the previous launch and change
only the three speed entries in the trial JSON. Start the commissioning
launch with motor power disconnected and check the loaded settings
before explicit authorization. Motion tracing is for brief recordings.

```bash
export EE403W_WHEEL_FEEDBACK=1 EE403W_PHYSICAL_MOTION_TRACE=1
export EE403W_VALIDATED_GEOMETRY_FILE="$HOME/.config/ee403w/validated-geometry-v5.json"
ros2 launch robot_bringup physical_manual.launch.py \
  config_path:="$HOME/.config/ee403w/robot-manual-speed.toml" enable_motion:=true \
  manual_speed_profile:="$HOME/.config/ee403w/manual-speed-trial.json" speed_validation:=true
```

Confirm the limits in a second sourced Pi terminal before permitting
motion.

```bash
ros2 param get /velocity_smoother max_velocity
ros2 param get /velocity_smoother min_velocity
```

For a passing stage, copy the trial JSON to
`~/.config/ee403w/manual-speed-approved.json`. Set its four stopping
fields to the validated bounds and add an `evidence` string pointing
to the recordings and measurements. Set `loaded_stopping_verified`,
`encoder_tracking_verified`, `mapping_verified`, `power_verified`,
`watchdogs_verified`, `directional_clearance_verified`, and
`deployment_approved` to true only after those checks pass. To deploy,
use the same launch with `manual_speed_profile` pointing to the
approved file and omit `speed_validation`. With motor power disconnected, verify the published
polygon and zero/nonzero decisions against the target set before
enabling powered motion with this file. Withdraw approval if any
check fails. The same process supports a separate signed profile at
the original V5 speed caps. Leave motion tracing off for normal driving.

## Rollback

Stop the rover, disconnect motor power, and Ctrl-C the manual launch.
The original profile remains available in the new code.

```bash
unset EE403W_PHYSICAL_MOTION_TRACE
export EE403W_WHEEL_FEEDBACK=1
export EE403W_VALIDATED_GEOMETRY_FILE="$HOME/.config/ee403w/validated-geometry-v5.json"
ros2 launch robot_bringup physical_manual.launch.py \
  config_path:="$HOME/.config/ee403w/robot-feedback-powered.toml" enable_motion:=true
```

For a code rollback on the Pi, with motor power disconnected and local
tracked edits preserved, run the commands below. If also reverting the
Mac GUI, use the same detached commit in the Mac integration worktree.
Your local TOMLs and geometry files stay where they are.

```bash
cd ~/ee403w_hardware_feedback
git status --short
git switch --detach 16f5b238dcd1a3c1f20e9e717e224b380bf5ecba
source /opt/ros/jazzy/setup.bash
(cd ros2_ws && colcon build --symlink-install --packages-select robot_base_bridge robot_bringup)
source ros2_ws/install/setup.bash
```

## Software verification

523 unit tests passed on the Mac and ARM Jazzy. All 19 Jazzy
integration tests passed. The live Jazzy simulator ran V5 and Trial 1
with virtual Uno feedback, clean forward/reverse and signed turns,
zero output during front and rear HardStop, and acknowledged
STOP/DISARM. Both runs saved PGM, YAML and PNG and continued publishing
SLAM afterward. The exporter refused a separate run with no STOP
service. Unit tests also rejected an unapproved normal launch profile,
checked the duty cap, and checked the signed envelope construction.
The Pi has not run the new candidate speeds. The validation above
is required before approving them.
