#!/usr/bin/env python3
"""Review a motor-free target capture or a supervised, bounded calibration pulse."""

import argparse
import json
import math
from pathlib import Path
import statistics
import time


AXES = {"forward": ("linear_mps", 1), "reverse": ("linear_mps", -1),
        "left": ("angular_rps", 1), "right": ("angular_rps", -1)}
TOP_SPEED = {"forward": 0.05, "reverse": 0.04, "left": 0.4, "right": 0.4}


def command_pulse(direction, speed, seconds):
    """Send one supervised pulse upstream of the live safety chain."""
    import rclpy
    from geometry_msgs.msg import TwistStamped
    from lifecycle_msgs.msg import State
    from lifecycle_msgs.srv import GetState
    from rclpy.node import Node
    from rclpy.signals import SignalHandlerOptions
    from std_srvs.srv import Trigger

    if not 0 < speed <= TOP_SPEED[direction] or not 0.2 <= seconds <= 2.0:
        raise ValueError("Use a positive speed within the physical cap and a 0.2–2.0 s pulse")
    if input(f"Clear lane and disconnect operator ready for {direction} at {speed:g} "
             f"for {seconds:g} s? Type AUTHORIZE: ").strip() != "AUTHORIZE":
        raise ValueError("Pulse canceled")
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = Node("physical_calibration_pulse")
    publisher = node.create_publisher(TwistStamped, "/cmd_vel_nav", 1)
    prepare = node.create_client(Trigger, "/physical_base/prepare_motion")
    stop = node.create_client(Trigger, "/physical_base/stop")
    monitor = node.create_client(GetState, "/collision_monitor/get_state")

    def call(client, request):
        if not client.wait_for_service(timeout_sec=2):
            raise RuntimeError(f"{client.srv_name} is unavailable")
        future = client.call_async(request)
        rclpy.spin_until_future_complete(node, future, timeout_sec=2)
        if not future.done():
            raise RuntimeError(f"{client.srv_name} did not answer")
        return future.result()

    def check_final_owner():
        owners = [(endpoint.node_namespace, endpoint.node_name)
                  for endpoint in node.get_publishers_info_by_topic("/cmd_vel")]
        if owners != [("/", "collision_monitor")]:
            raise RuntimeError(f"Expected Collision Monitor as sole final velocity publisher, got {owners}")

    def send(magnitude):
        msg = TwistStamped()
        msg.header.stamp = node.get_clock().now().to_msg()
        msg.header.frame_id = "base_link"
        axis, sign = AXES[direction]
        if axis == "linear_mps":
            msg.twist.linear.x = sign * magnitude
        else:
            msg.twist.angular.z = sign * magnitude
        publisher.publish(msg)

    prepare_attempted = False
    try:
        if not stop.wait_for_service(timeout_sec=2):
            raise RuntimeError("STOP service is unavailable")
        if call(monitor, GetState.Request()).current_state.id != State.PRIMARY_STATE_ACTIVE:
            raise RuntimeError("Collision Monitor must be active")
        check_final_owner()
        subscribers = node.get_subscriptions_info_by_topic("/cmd_vel_nav")
        if not any((ep.node_namespace, ep.node_name) == ("/", "velocity_smoother") for ep in subscribers):
            raise RuntimeError("Velocity smoother is not subscribed to /cmd_vel_nav")
        prepare_attempted = True
        response = call(prepare, Trigger.Request())
        if not response.success:
            raise RuntimeError(response.message)
        deadline = time.monotonic() + seconds
        while time.monotonic() < deadline:
            check_final_owner()
            send(speed)
            time.sleep(0.05)
        for _ in range(10):
            send(0.0)
            time.sleep(0.05)
    finally:
        try:
            if prepare_attempted:
                send(0.0)
                response = call(stop, Trigger.Request())
                print(response.message)
                if not response.success:
                    raise RuntimeError("Use the physical disconnect immediately. DISARM was unconfirmed.")
        finally:
            node.destroy_node()
            rclpy.try_shutdown()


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
    from lidar_robot.odometry import signed_delta

    key, sign = AXES[direction]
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
    if any(x != 0 or w != 0 for s, _, x, w in final if s > zero):
        raise ValueError("Final command was interrupted by zero or the bag contains multiple pulses")
    pulse_rows = [r for r in trace if first_command <= r["encoder_stamp_ns"] < zero]
    moving = next((row for i, row in enumerate(pulse_rows[:-2])
                   if all(sign * item["odometry"][key] > threshold for item in pulse_rows[i:i + 3])), None)
    drive = [r for r in trace if first_command <= r["trace_stamp_ns"] < zero
             and r.get("acknowledged_wire_duty") and any(r["acknowledged_wire_duty"])]
    if moving is None or not drive:
        raise ValueError(f"No sustained motion. Observed wire duties: "
                         f"{sorted({tuple(row['acknowledged_wire_duty']) for row in drive})}")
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
    left = statistics.median(r["odometry"]["left_mps"] for r in pulse_rows)
    right = statistics.median(r["odometry"]["right_mps"] for r in pulse_rows)
    moving_left = statistics.median(abs(r["odometry"]["left_mps"]) for r in pulse_rows
                                    if r["encoder_stamp_ns"] >= moving["encoder_stamp_ns"])
    moving_right = statistics.median(abs(r["odometry"]["right_mps"]) for r in pulse_rows
                                     if r["encoder_stamp_ns"] >= moving["encoder_stamp_ns"])
    initial_counts = pulse_rows[0]["encoder"]
    final_counts = after[stopped]["encoder"]
    return {
        "direction": direction,
        "breakaway_wire_permille": duties[-1]["acknowledged_wire_duty"],
        "median_linear_mps": statistics.median(r["odometry"]["linear_mps"] for r in pulse_rows),
        "median_angular_rad_s": statistics.median(r["odometry"]["angular_rps"] for r in pulse_rows),
        "median_left_mps": left,
        "median_right_mps": right,
        "moving_wheel_magnitude_imbalance_mps": moving_left - moving_right,
        "left_raw_encoder_delta": signed_delta(final_counts["left_count"], initial_counts["left_count"]),
        "right_raw_encoder_delta": signed_delta(final_counts["right_count"], initial_counts["right_count"]),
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


def draft_profile(output, results):
    """Collect axle measurements and use the recorded maxima as starting bounds."""
    from lidar_robot.recovery_geometry import AxleEnvelope
    from lidar_robot.validated_geometry import CHECKS

    rows = [json.loads(path.read_text()) for path in results]
    directions = {row.get("direction") for row in rows}
    if not set(AXES) <= directions:
        raise ValueError("Provide successful loaded pulse JSON for forward, reverse, left and right")

    prompts = {
        "rear": "Rear-most rigid/caster point from driven axle, signed metres (negative)",
        "front": "Front-most rigid/caster point from driven axle, metres",
        "right": "Right-most including tires/caster from axle midpoint, signed metres (negative)",
        "left": "Left-most including tires/caster from axle midpoint, metres",
        "margin": "Additional conservative uncertainty allowance, metres (positive)",
    }
    profile = {key: float(input(f"{prompt}: ")) for key, prompt in prompts.items()}
    envelope = AxleEnvelope(**profile)
    if envelope.margin <= 0 or envelope.left - envelope.right <= 0.3488:
        raise ValueError("Use a positive margin and measure the full outline outside both wheel centres")
    for direction in AXES:
        unit = "m" if direction in ("forward", "reverse") else "rad"
        field = "stopping_distance_m" if unit == "m" else "stopping_yaw_rad"
        observed = max(row[field] for row in rows if row["direction"] == direction)
        bound = float(input(f"{direction} adopted stopping bound in {unit} "
                            f"(observed maximum {observed:.4f}, include uncertainty): "))
        if not math.isfinite(bound) or bound <= observed:
            raise ValueError(f"Adopted {direction} bound must exceed the observed maximum")
        profile[f"{direction}_stop_{unit}"] = bound
    profile["evidence"] = ", ".join(str(path.resolve()) for path in results)
    profile.update(dict.fromkeys((*CHECKS, "deployment_approved"), False))
    with output.open("x") as stream:
        json.dump(profile, stream, indent=2)
        stream.write("\n")
    print(f"Wrote unapproved calibration draft to {output}")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    sub = parser.add_subparsers(dest="command", required=True)
    run = sub.add_parser("pulse")
    run.add_argument("bag", type=Path)
    run.add_argument("direction", choices=("forward", "reverse", "left", "right"))
    command = sub.add_parser("command", help="run one explicitly authorized powered pulse")
    command.add_argument("direction", choices=AXES)
    command.add_argument("speed", type=float, help="m/s for translation or rad/s for rotation")
    command.add_argument("--seconds", type=float, default=1.0)
    draft = sub.add_parser("draft", help="collect measured geometry and write an unapproved profile")
    draft.add_argument("output", type=Path)
    draft.add_argument("pulse_results", type=Path, nargs="+")
    check = sub.add_parser("target")
    check.add_argument("bag", type=Path)
    check.add_argument("x", type=float)
    check.add_argument("y", type=float)
    check.add_argument("--tolerance", type=float, default=0.04)
    args = parser.parse_args()
    try:
        if args.command == "command":
            command_pulse(args.direction, args.speed, args.seconds)
            return 0
        if args.command == "draft":
            draft_profile(args.output, args.pulse_results)
            return 0
        result = (pulse(args.bag, args.direction) if args.command == "pulse"
                  else target(args.bag, args.x, args.y, args.tolerance))
    except KeyboardInterrupt:
        return 130
    except (ValueError, RuntimeError, OSError, KeyError) as error:
        parser.exit(1, f"{error}\n")
    print(json.dumps(result, indent=2))
    return 0 if result.get("passed", True) else 1


if __name__ == "__main__":
    raise SystemExit(main())
