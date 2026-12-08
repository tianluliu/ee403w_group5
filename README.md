# EE403W Manual LiDAR Mapping Rover

Penn State EE403W Group 5 built a manually driven indoor rover that
creates a live 2D occupancy map from LiDAR and wheel odometry. An
operator drives it from a Mac, watches the map in Foxglove, and
downloads the occupancy grid after stopping. The team physically
accepted the final implementation at
`7ce50a0cbd17b10319ab492058e63a3c44c7e4a9`.

- [Final demo commands](FINAL_DEMO.md)
- [Final handoff, verification, and recovery](FINAL_HANDOFF.md)
- [Sanitized calibration and restoration](docs/final-calibration/README.md)

## Hardware and software

The rover uses a Raspberry Pi 4 Model B running Ubuntu 24.04 ARM64 and
ROS 2 Jazzy, an Arduino Uno connected by USB, a Cytron MDD10A motor
driver, two 12 V Pololu 37D gearmotors with encoders, and a passive front
caster. A RPLIDAR C1 scans from directly above the driven axle. The
battery is nominally 12.8 V, with a physical disconnect for motor power.
The Mac needs Python 3.11 or later with Tk, OpenSSH, and Foxglove Studio.
The Uno runs firmware `uno-1.1` with capability `03`. Protocol v1
uses 115200-baud ASCII frames with a sequence number and XOR checksum.

```text
Mac Tk WASD → SSH → Pi manual_receiver → velocity_smoother
  → physical_twist_governor → collision_monitor → physical_base
  → USB serial → Uno → MDD10A → wheels

Wheel encoders → Uno → physical_base → /odom and odom → base_link
RPLIDAR C1 → /scan → SLAM Toolbox → /map and map → odom
Static LiDAR mount → base_link → laser
ROS map, scan, odometry, and TF → read-only Foxglove bridge → Mac
```

The base uses closed-loop V5 wheel feedback with nominal 8,400 counts per
wheel revolution, forward encoder signs left +1 and right −1, positive
motor polarity on both sides, 45 mm wheel radius, and 348.8 mm track.
The `base_link` origin is the driven axle midpoint. The corrected
`base_link → laser` transform is `(0, 0, 0.127)` m with yaw π. See the
[wire protocol and ROS interfaces](docs/interfaces.md) and
[Uno sketch](firmware/rover_uno/rover_uno.ino).

## Operation and safety

W and S request forward and reverse. A and D turn left and right.
Release requests zero. Space immediately requests STOP/DISARM. The V5
caps are 0.05 m/s forward, 0.04 m/s reverse, 0.4 rad/s turning, and
500 permille duty.

Protected mode is the default. HardStop and FootprintApproach can
limit commands. Explicit supervised mode gives obstacle advisories
and requires operator steering in a segregated area with a spotter
at the motor-power disconnect. Both modes require deliberate motor
authorization and retain scan/TF, power, encoder, emergency-stop, and
communication protections. A brief link delay can hold zero while
retaining authorization. Motion requires fresh input and a sustained
link loss revokes authorization.

**Save & Download Map** confirms DISARM, saves through ROS, and
downloads the original PGM and YAML plus a lossless PNG. The default
Mac destination is `~/Downloads/EE403W Maps/`.

## Scope and verification

The physical finish was manual driving and live LiDAR mapping,
including supervised and protected operation, Foxglove, and map
export. The final implementation passed 523 unit tests on Mac and ARM
Jazzy and 20 ROS integration tests on the ARM Jazzy system. Details and
limitations are in the [handoff](FINAL_HANDOFF.md).

Autonomous frontier exploration, Nav2, recovery, and simulator code
remain in the repository as historical development. Autonomous
physical exploration was outside final acceptance. See
[exploration design](docs/EXPLORATION.md) and the
[historical runbook](docs/RUNBOOK.md) to reproduce the earlier work.
