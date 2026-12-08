# Final V5 calibration snapshot

These files preserve the validated parameters read from the deployed Pi.
They are references outside the runtime configuration directory. The demo
launch consumes operator-owned files in `~/.config/ee403w/`.

| Reference | Local restore name |
| --- | --- |
| [Powered manual TOML](robot-feedback-powered.toml) | `robot-feedback-powered.toml` |
| [Motor-disabled preview TOML](robot-feedback-preview.toml) | `robot-feedback-preview.toml` |
| [Approved V5 geometry](validated-geometry-v5.json) | `validated-geometry-v5.json` |

The two USB device identifiers were replaced with placeholders. The
geometry evidence text uses a relative `rover-runs/` path to refer to
the original Pi recordings. The numeric calibration, polarity, operating
limits, and approval fields match the deployed files.

## Restore on a replacement Pi

Keep motor power disconnected. From a clone at the final release, use
the commands below. They preserve existing local files.

```bash
cd ~/ee403w_hardware_feedback
install -d -m 700 "$HOME/.config/ee403w"
cp -n docs/final-calibration/robot-feedback-preview.toml \
  docs/final-calibration/robot-feedback-powered.toml \
  docs/final-calibration/validated-geometry-v5.json "$HOME/.config/ee403w/"
ls -l /dev/serial/by-id
```

In each local TOML, set `arduino_port` to the Uno device and
`lidar_port` to the separate RPLIDAR C1 device. Identify them by
unplugging and replugging one USB device at a time while motor power
is disconnected. Keep the baud rates at 115200 and 460800
respectively. Verify the preview before selecting the powered file.
The Pi operator needs `dialout` for serial access and `video` for
the installed `vcgencmd`. Log out and back in after changing groups.

## Preserved calibration

- Wheel radius 0.045 m, wheel-center track 0.3488 m, 8,400 quadrature counts
  per wheel revolution, encoder signs +1 and −1, motor signs +1 and +1.
- Axle-relative footprint x −0.06 to +0.26 m, y ±0.19 m, with 0.02 m padding.
- C1 frame `laser`, mount `(0, 0, 0.127)` m, yaw π, Standard mode near 10 Hz.
- V5 speed caps 0.05 m/s forward, 0.04 m/s reverse and 0.4 rad/s in either
  turn direction. Host and Uno duty cap 500 permille.
- Adopted V5 braking envelopes use 0.10 m translation and 0.80 rad rotation
  in each signed direction.
- Host drive period 100 ms, command TTL 250 ms, Uno link watchdog 500 ms.
  The 150 ms movement and encoder deadlines and 350 ms session watchdog
  are part of the tested host source.
