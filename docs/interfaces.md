# Interfaces

Status: current software interfaces for the documented baseline. Simulation/ROS interfaces below are implemented and exercised unless explicitly marked physical/pending.

## 1. Conventions

- Units: metres, seconds, radians.
- Frames follow REP-103/REP-105 conventions: x forward, y left, z up, positive yaw counter-clockwise.
- `Twist.linear.x` is forward velocity of `base_link`.
- `Twist.angular.z` is yaw rate.
- Hardware-dependent physical values live in `config/robot.toml`; unknown values stay unset.
- `config/robot.mock.toml` contains simulation-only values.

## 2. ROS 2 topics

### Core runtime topics

| Topic | Type | Current publisher | Main consumers | Status |
|---|---|---|---|---|
| `/scan` | `sensor_msgs/LaserScan` | `mock_robot_node` in simulation; `sllidar_node` on real C1 | SLAM Toolbox, Nav2 costmaps/collision monitor | implemented |
| `/cmd_vel` | `geometry_msgs/Twist` | Nav2 collision-monitor output | `mock_robot_node` | simulation only |
| `/cmd_vel` | `geometry_msgs/TwistStamped` | physical collision monitor or manual operator in hardware-only mode | `physical_base` | motion opt-in |
| `/odom` | `nav_msgs/Odometry` | `mock_robot_node` or `physical_base`, depending on launch | Nav2/TF consumers | physical path requires calibration |
| `/physical/encoders` | `std_msgs/String` JSON | `physical_base` at 1 Hz | operator | raw counts, wheel-forward deltas and velocities, pose, link/MCU state |
| `/physical/motion_trace` | `std_msgs/String` JSON | `physical_base` with trace enabled | calibration and run analysis | encoder and trace stamps, odometry, acknowledged wire duties, freshness, lease and hold status |
| `/physical/base_fault` | `std_msgs/String`, transient local | `physical_base` on hard fault | autonomous explorer and operator | latched restart-required fault reason |
| `/diagnostics` | `diagnostic_msgs/DiagnosticArray` | `physical_base` at 1 Hz | operator | Uno health |
| `/map` | `nav_msgs/OccupancyGrid` | SLAM Toolbox | Nav2, explorer, visualization | implemented |
| `/tf` | `tf2_msgs/TFMessage` | SLAM/odometry publishers | all TF consumers | implemented |
| `/tf_static` | `tf2_msgs/TFMessage` | LiDAR mount publisher | all TF consumers | implemented in simulation |

### Simulation topics

| Topic | Type | Publisher | Purpose |
|---|---|---|---|
| `/sim/path` | `nav_msgs/Path` | `mock_robot_node` | bounded simulated trajectory |
| `/sim/world` | `visualization_msgs/MarkerArray` | `mock_robot_node` | ground-truth world/robot markers |

### Exploration topics

| Topic | Type | Publisher | Purpose |
|---|---|---|---|
| `/exploration/goal_preview` | `geometry_msgs/PoseStamped` | `robot_explorer` | best current frontier goal |
| `/exploration/markers` | `visualization_msgs/MarkerArray` | `robot_explorer` | frontier/goal visualization |
| `/exploration/complete` | `std_msgs/Bool` | `robot_explorer` | `true` on completion |

### Other project topic

| Topic | Type | Publisher | Purpose |
|---|---|---|---|
| `/robot/heartbeat` | `std_msgs/Header` | `robot_base_bridge/heartbeat_node` | graph liveness only; not motor safety |

A final product start service and software `/estop` interface are not yet finalized.

## 3. Nav2 actions used by exploration

| Action | Type | Use |
|---|---|---|
| `/compute_path_to_pose` | `nav2_msgs/action/ComputePathToPose` | validate a frontier goal |
| `/navigate_to_pose` | `nav2_msgs/action/NavigateToPose` | execute the validated goal |

The explorer chooses the destination; Nav2 owns path planning/control.

## 4. TF chain and ownership

Required chain:

```text
map -> odom -> base_link -> laser
```

### Simulation with SLAM (`sim_slam` / `sim_nav`)

| Edge | Owner |
|---|---|
| `map -> odom` | SLAM Toolbox |
| `odom -> base_link` | `mock_robot_node` |
| `base_link -> laser` | `mock_robot_node` static broadcaster |

### Standalone simulator (`sim.launch.py`)

SLAM is intentionally absent. `robot_bringup` publishes a simulation-only identity `map -> odom` so the scene can be visualized in a map frame.

### Physical robot

| Edge | Intended owner |
|---|---|
| `map -> odom` | SLAM Toolbox |
| `odom -> base_link` | `physical_base` from Uno encoder odometry |
| `base_link -> laser` | static transform from measured mount |

Exactly one publisher may own each edge.

## 5. LiDAR interface

Real sensor: RPLIDAR C1 through `sllidar_ros2`.

Development settings:
- serial baud: 460800
- scan frame: `laser`
- scan mode: Standard
- prefer `/dev/serial/by-id/...` over `/dev/ttyUSB*`

Live C1 `/scan` data has been demonstrated on ROS 2 Jazzy.

The production mount transform is still pending physical measurement.

## 6. Raspberry Pi to Arduino serial protocol, version 1

Framing and mock behavior are implemented in:
- `src/lidar_robot/protocol.py`
- `src/lidar_robot/mock_mcu.py`
- `src/lidar_robot/bridge.py`

The [Uno sketch](../firmware/rover_uno/rover_uno.ino) implements this protocol. `SerialTransport` provides one exclusive pyserial connection and leaves parsing and sequence numbers to `MotorBridge`.

### 6.1 Framing

```text
$<CMD>,<field>,<field>,...*<HH>\n
```

- ASCII only.
- `HH` is XOR of bytes between `$` and `*`, as two uppercase hex digits.
- Entire frame is at most 64 bytes.
- `$` restarts framing.
- Bytes outside a frame are ignored.
- configured Arduino serial baud: 115200, 8N1

### 6.2 Host commands

| Command | Fields | Effect |
|---|---|---|
| `HELLO` | `seq` | protocol/firmware/capability/state reply |
| `ARM` | `seq` | zero outputs, clear fault, enter ARMED |
| `DISARM` | `seq` | zero outputs, enter DISARMED |
| `DRV` | `seq,left,right,ttl_ms` | set open-loop duty while ARMED |
| `STOP` | `seq` | zero outputs immediately |
| `PING` | `seq` | liveness |
| `STAT` | `seq` | state/output/status report |
| `ENC` | `seq` | read atomic encoder snapshot when capability `0x02` is present |

`left`/`right` are duty permille bounded by the MCU cap. `ttl_ms` must be 1..1000.

### 6.3 Replies

| Reply | Meaning |
|---|---|
| `ACK,seq,state` | accepted |
| `NAK,seq,reason` | rejected |
| `HELLO,seq,proto,fw_id,caps,state` | capability/state report |
| `STAT,seq,state,left,right,ttl_remaining_ms,fault,uptime_ms` | status |
| `ENC,seq,left_count,right_count,sample_uptime_ms,state` | cumulative raw left/right counts, sample time, and current MCU state |

NAK reasons: `BAD_FRAME`, `BAD_ARGS`, `UNKNOWN_CMD`, `NOT_ARMED`, `RANGE`, `TTL`.

Capability `0x01` indicates encoder hardware and `0x02` indicates optional
`ENC` telemetry. Firmware `uno-1.1` advertises `03`. The two counters and
sample uptime are captured together while AVR interrupts are masked. Each
counter is rendered as signed decimal int32 and wraps at the signed
boundaries. Uptime is uint32 milliseconds. The host takes signed modular
deltas and applies the measured wheel-forward polarity. Each read is
non-destructive. Resetting the MCU resets the counters. Any future
software count reset would require a separate explicit command.

The extension stays at protocol v1 because existing request and reply
formats, sequence numbering, framing, and earlier capability bits retain
their meaning. Updated hosts request `ENC` only when bit `0x02` is set.
Older firmware can still handshake and replies `UNKNOWN_CMD` to an
unsupported request. The physical ROS node requires the new capability
and reports that the Uno needs to be reflashed if it is missing.

### 6.4 Safety behavior required of physical firmware

1. reset/power-up/brown-out/watchdog reset -> DISARMED, outputs zero
2. ARM is required to leave DISARMED
3. command TTL expiry -> outputs zero
4. link timeout while ARMED -> outputs zero, DISARMED, `LINK_TIMEOUT`
5. evaluate time before processing newly received bytes
6. rejected `DRV` while ARMED -> outputs zero
7. corrupt/unknown input never creates motion
8. MCU independently enforces duty cap

The Uno applies a 500‰ duty cap and runs the link watchdog at 500 ms.
Nonnegative commands use DIR LOW and negative commands use DIR HIGH.
Physical forward polarity for each wheel requires a bench check.

Current mock/default timing:
- command period 100 ms
- command TTL 250 ms
- link timeout 500 ms

### 6.5 Host obligations

`MotorBridge` currently:
- connects/HELLO
- arms
- sends twist through kinematics/duty conversion
- STOP/DISARM
- PING/STAT
- validates sequence/replies
- gates motion on `safety.motors_enabled`
- rejects unsafe mock-to-real configuration
- fails safe to STOP

The physical base owns the serial connection and the motor commands. It
allows bootloader startup after opening USB, flushes input, then performs
HELLO and an acknowledged DISARM before sampling. It sends STOP and DISARM
on orderly shutdown. Transport or odometry faults inhibit the node until
operator restart. There is no automatic serial reconnect. An unexpected
watchdog disarm inhibits motion until the operator calls
`/physical_base/prepare_motion` in a motion-enabled launch.

The physical `/cmd_vel` uses fresh, base-relative `TwistStamped` messages.
Only an explicit preparation request authorizes a new physical session.
The operator uses `/physical_base/prepare_motion`. Powered frontier exploration
uses `/physical_base/prepare_autonomous_motion` after each validated path and
before `NavigateToPose`. The autonomous service cannot clear the hold from an
operator STOP or an observed watchdog disarm. The explorer publishes completion
only after `/physical_base/stop` confirms DISARM. The powered launch shuts down
the physical base if the explorer or the separate readiness monitor exits.
A validated goal can wait for a fresh healthy readiness report. If health
drops after preparation, `/physical_base/revoke_autonomous_motion` clears the
unused authorization and acknowledges DISARM without clearing an operator
or watchdog hold.
A successful autonomous preparation returns a unique lease ID in the
Trigger response message. The explorer renews that ID on
`/physical/autonomous_keepalive` (`std_msgs/String`, 5 Hz) from submission
through the outer `NavigateToPose` result. The base uses steady time
and expires the lease after 2 s without its matching heartbeat. A lease
must receive its first heartbeat before motion. A late heartbeat or an
old goal ID cannot restore expired or revoked authorization.

While a leased session is active, a fresh zero or stale/missing command
sets zero duty at the next control poll and refreshes it at the normal
command cadence. A later fresh command may resume the same goal without
another ARM. A malformed command revokes authorization immediately.
Manual motion without a lease still disarms on stale input. Lease expiry
and `/physical_base/stop` send STOP/DISARM and latch the hold. The Uno's
independent drive TTL and link watchdog continue to apply if the base dies.

The explorer stops heartbeats on the outer navigation result and calls
`/physical_base/revoke_autonomous_motion`. STOP/DISARM acknowledgement
is required before settling or suppressing the completed goal. If
revocation is unconfirmed, exploration faults and no new goal starts.
The service cannot clear an operator or watchdog hold.

The 150 ms physical host write timeout is independent of the Uno's 250 ms
drive TTL and 500 ms link watchdog. `/physical/encoders` includes the
latest and maximum write and request elapsed times in milliseconds, plus
the most recent serial error. A request attempt includes the write and
reply wait, or the elapsed time until failure. A quiet ENC timeout drops
queued velocity, suspends odometry publication and sends one immediate
STOP when ARMED. Recovery requires an acknowledged STOP with the same
armed state, then a valid advancing encoder sample on the next poll
within 150 ms of the failed request's start. The base waits for velocity
stamped after recovery before resuming under the existing authorization.
A second miss, recovery deadline, unconfirmed STOP, malformed reply,
hard transport failure or unexpected DISARM latches the base and
publishes `/physical/base_fault`. The diagnostic payload also reports
ENC request latency, poll gaps, last odometry age, and the timeout count.
The autonomous explorer stops attempting goals, cancels outstanding
navigation when possible, and requests STOP/DISARM. Restart after
inspection to clear the base fault.

## 7. Simulation/control interfaces

| Module | Purpose |
|---|---|
| `lidar_robot.kinematics` | differential-drive Twist/wheel/duty conversion |
| `lidar_robot.mock_mcu.MockMotorController` | simulated Arduino safety/controller |
| `lidar_robot.transport.LoopbackTransport` | in-memory byte transport + fault injection |
| `lidar_robot.bridge.MotorBridge` | host protocol client and safety gate |
| `lidar_robot.simulator.Simulator2D` | differential-drive physics/collision |
| `lidar_robot.world.World` | 2D geometry/raycast world |
| `lidar_robot.mock_lidar.MockLidar` | simulated LaserScan data |
| `lidar_robot.exploration` | ROS-independent frontier algorithms |
| `robot_mock/mock_robot_node` | ROS simulator integration |
| `robot_explorer/explorer_node` | ROS exploration state machine |

## 8. Configuration interface

- `config/robot.toml`: real robot; unknown physical values omitted; motors disabled by default.
- `config/robot.mock.toml`: simulation-only; `[meta] mock = true`.
- `load_config(path)` returns immutable `RobotConfig`.
- unknown keys/types/non-finite/out-of-range values are errors.
- `cfg.missing(scope)` reports missing values.
- `cfg.require_complete(scope)` rejects incomplete or mock config for hardware-dependent scopes.

## 9. Physical dimensions still required

Before final physical integration, measure/confirm:
- wheel radius
- track width
- footprint/body dimensions
- LiDAR x/y/z/yaw mount
- motor output speed/calibration
- each encoder and motor polarity, and independent count-scale verification

## Optional benchmark output

Explorer parameters `benchmark_path` (default empty/disabled) and
`benchmark_label` (default empty) select exclusive-create JSONL output and trial
provenance. Recording requires `autonomous=true` and adds a `/odom` subscription
(depth 100). No topic/action/TF publishers change. Schema version 1 and metric
semantics are defined in `BENCHMARKING.md`.

Optional `benchmark_tf_diagnostics=false` enables read-only TF probes and
`/plan` (`nav_msgs/Path`, depth 1) / `/rosout` (`rcl_interfaces/Log`, depth 100)
subscriptions when benchmark output is configured. Additive JSONL fields and
events are defined in `TF_DIAGNOSTICS.md`; no ROS publishers or TF owners change.

## Simulator control diagnostics (optional)

`sim_nav`/`sim_slam` launch argument `control_diagnostics=false` forwards a bool
to `mock_robot`. When true, `/sim/control_diagnostics` publishes 1 Hz JSON in
`std_msgs/String` (reliable/volatile, depth 10), schema documented in
`SIM_DIAGNOSTICS.md`. No control/TF topic ownership changes. The mock MCU now
accepts an optional observation callback and exposes read-only
`diagnostic_state()`; neither sends frames nor ticks/refreshes deadlines.

### Physical recovery action

Powered physical exploration routes the NavigateToPose tree's BackUp
step to `/physical_backup` using Jazzy's `nav2_msgs/action/BackUp`.
The endpoint publishes stamped reverse or zero commands to
`/cmd_vel_nav`. The physical smoother publishes `/cmd_vel_smoothed`
to Collision Monitor, which owns final `/cmd_vel` for the base. The
endpoint reads measured `/odom`, the autonomous keepalive and physical
diagnostics. The base remains the sole owner of the lease, motor session
and Uno serial connection. The tree requests 0.15 m, 0.025 m/s and 15 s.
The endpoint rejects requests exceeding 0.20 m, 0.03 m/s or 15 s.
Normal and simulated navigation use the stock recovery endpoint.

The physical monitor uses `VelocityPolygonSlowReverse` with a 0.80
multiplier in the existing reverse envelope. Its outline is published
on `/physical_reverse_slow_zone`. `VelocityPolygonSlow` and
`/physical_slow_zone` retain the 0.20 policy for the other direction
ranges. `VelocityPolygonHardStop` still takes priority.
