#!/usr/bin/env python3
"""Review a motor-free target capture or a supervised, bounded calibration pulse."""

import argparse
import json
import math
from pathlib import Path
import statistics


def records(bag, topics):
    import rosbag2_py
    from rclpy.serialization import deserialize_message
    from rosidl_runtime_py.utilities import get_message

    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=str(bag)),
                rosbag2_py.ConverterOptions("", ""))
    types = {row.name: get_message(row.type) for row in reader.get_all_topics_and_types()
             if row.name in topics}
    for topic in topics:
        if topic not in types:
            raise ValueError(f"Bag is missing {topic}")
    reader.set_filter(rosbag2_py.StorageFilter(topics=list(topics)))
    while reader.has_next():
        name, raw, stamp = reader.read_next()
        yield name, deserialize_message(raw, types[name]), stamp


def stamp_ns(stamp):
    return stamp.sec * 10**9 + stamp.nanosec


def pulse(bag, direction):
    axes = {"forward": ("linear_mps", 1), "reverse": ("linear_mps", -1),
            "left": ("angular_rps", 1), "right": ("angular_rps", -1)}
    key, sign = axes[direction]
    trace = []
    final = []
    for topic, message, recorded in records(bag, {"/cmd_vel", "/physical/motion_trace"}):
        if topic == "/physical/motion_trace":
            row = json.loads(message.data)
            if row["odometry"] is not None:
                trace.append(row)
        else:
            final.append((recorded, stamp_ns(message.header.stamp), message.twist.linear.x, message.twist.angular.z))
    trace.sort(key=lambda row: row["encoder_stamp_ns"])
    threshold = 0.002 if key == "linear_mps" else 0.02
    first = next(((recorded, stamp) for recorded, stamp, x, w in final
                  if sign * (x if key == "linear_mps" else w) > 0), None)
    if first is None:
        raise ValueError("Pulse never received a nonzero final command")
    first_command, command_stamp = first
    zero = next((s for s, _, x, w in final if s > first_command and x == 0 and w == 0), None)
    if zero is None:
        raise ValueError("Record a final zero and the complete stop tail")
    pulse_rows = [r for r in trace if first_command <= r["encoder_stamp_ns"] < zero]
    moving = next((row for i, row in enumerate(pulse_rows[:-2])
                   if all(sign * item["odometry"][key] > threshold for item in pulse_rows[i:i + 3])), None)
    drive = [r for r in trace if first_command <= r["trace_stamp_ns"] < zero
             and r.get("acknowledged_wire_duty") and any(r["acknowledged_wire_duty"])]
    if moving is None or not drive:
        raise ValueError("No sustained motion with acknowledged duty")
    after = [r for r in trace if r["encoder_stamp_ns"] >= zero]
    stopped = next((i for i in range(1, len(after) - 2)
                    if all(abs(r["odometry"]["linear_mps"]) <= 0.002
                           and abs(r["odometry"]["angular_rps"]) <= 0.02 for r in after[i:i + 3])), None)
    if stopped is None:
        raise ValueError("No sustained stationary samples after final zero")
    prior = [r for r in trace if r["encoder_stamp_ns"] <= zero]
    if not prior:
        raise ValueError("Missing odometry at stop onset")
    initial = prior[-1]["odometry"]
    tail = [row["odometry"] for row in after[:stopped + 3]]
    duties = [r for r in drive if r["trace_stamp_ns"] <= moving["encoder_stamp_ns"]]
    if not duties:
        raise ValueError("First motion precedes recorded duty acknowledgement")
    return {
        "direction": direction,
        "breakaway_wire_permille": duties[-1]["acknowledged_wire_duty"],
        "median_linear_mps": statistics.median(r["odometry"]["linear_mps"] for r in pulse_rows),
        "median_angular_rad_s": statistics.median(r["odometry"]["angular_rps"] for r in pulse_rows),
        "median_left_mps": statistics.median(r["odometry"]["left_mps"] for r in pulse_rows),
        "median_right_mps": statistics.median(r["odometry"]["right_mps"] for r in pulse_rows),
        "command_stamp_to_ack_ms": (drive[0]["trace_stamp_ns"] - command_stamp) / 1e6,
        "command_stamp_to_motion_ms": (moving["encoder_stamp_ns"] - command_stamp) / 1e6,
        "zero_record_to_still_ms": (after[stopped]["encoder_stamp_ns"] - zero) / 1e6,
        "stopping_distance_m": max(math.hypot(p["x"] - initial["x"], p["y"] - initial["y"]) for p in tail),
        "stopping_yaw_rad": max(abs(math.remainder(p["yaw"] - initial["yaw"], math.tau)) for p in tail),
    }


def target(bag, x, y, tolerance):
    estimates = []
    for _, scan, _ in records(bag, {"/scan"}):
        if scan.header.frame_id != "laser":
            raise ValueError("Expected the calibrated laser frame")
        found = []
        for i, r in enumerate(scan.ranges):
            if scan.range_min <= r <= scan.range_max:
                angle = scan.angle_min + i * scan.angle_increment
                found.append(math.hypot(r * math.cos(angle) - x, r * math.sin(angle) - y))
        estimates.append(min(found, default=math.inf))
    hits = sum(error <= tolerance for error in estimates)
    return {"scans": len(estimates), "matched": hits, "passed": len(estimates) >= 10 and hits >= 0.9 * len(estimates)}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    sub = parser.add_subparsers(dest="command", required=True)
    run = sub.add_parser("pulse")
    run.add_argument("bag", type=Path)
    run.add_argument("direction", choices=("forward", "reverse", "left", "right"))
    check = sub.add_parser("target")
    check.add_argument("bag", type=Path)
    check.add_argument("x", type=float)
    check.add_argument("y", type=float)
    check.add_argument("--tolerance", type=float, default=0.04)
    args = parser.parse_args()
    try:
        result = (pulse(args.bag, args.direction) if args.command == "pulse"
                  else target(args.bag, args.x, args.y, args.tolerance))
    except (ValueError, RuntimeError) as error:
        parser.exit(1, f"{error}\n")
    print(json.dumps(result, indent=2))
    return 0 if result.get("passed", True) else 1


if __name__ == "__main__":
    raise SystemExit(main())
