#!/usr/bin/env python3
"""Review a motor-free target capture or a supervised, bounded calibration pulse."""

import argparse
from datetime import datetime, timezone
import json
import math
import os
from pathlib import Path
import signal
import statistics
import subprocess
import time
from uuid import uuid4


AXES = {"forward": ("linear_mps", 1), "reverse": ("linear_mps", -1),
        "left": ("angular_rps", 1), "right": ("angular_rps", -1)}
TOP_SPEED = {"forward": 0.05, "reverse": 0.04, "left": 0.4, "right": 0.4}
LOW_SPEED_TRIALS = (("ccw-low", "left", 0.08), ("cw-low", "right", 0.08),
                    ("forward-low", "forward", 0.025), ("reverse-low", "reverse", 0.020))


REQUIRED_TOPICS = {"/cmd_vel_nav", "/cmd_vel_smoothed", "/cmd_vel", "/physical/motion_trace",
                   "/physical/encoders", "/odom", "/scan"}
BAG_TOPICS = REQUIRED_TOPICS | {"/tf", "/tf_static", "/collision_monitor_state", "/physical/base_fault"}
RAW_SMOOTHER = "/cmd_vel_smoothed_raw"
CURVE_SPEED = 0.035
CURVE_YAW = 0.164
UPSTREAM_GAP_NS = 150_000_000  # The deployed physical velocity smoother timeout.
POST_ASSIST_SETTLE_NS = 150_000_000
MAX_UNPAIRED_NS = 150_000_000



def command_pulse(direction, speed, seconds, recorder=None, *, expected_control=None, yaw=0.0):
    """Send one supervised pulse upstream of the live safety chain."""
    import rclpy
    from lidar_robot.wheel_feedback import FEEDBACK_PROFILE
    from geometry_msgs.msg import TwistStamped
    from lifecycle_msgs.msg import State
    from lifecycle_msgs.srv import GetState
    from rclpy.node import Node
    from rclpy.signals import SignalHandlerOptions
    from std_msgs.msg import String
    from std_srvs.srv import Trigger

    if not 0 < speed <= TOP_SPEED[direction] or not 0.2 <= seconds <= 2.0:
        raise ValueError("Use a positive speed within the physical cap and a 0.2–2.0 s pulse")
    if yaw and (direction not in ("forward", "reverse") or not abs(yaw) <= TOP_SPEED["left"]
                or expected_control != FEEDBACK_PROFILE):
        raise ValueError("A combined pulse requires translating feedback and yaw within the angular cap")
    arc = f" with yaw {yaw:+g} rad/s" if yaw else ""
    if input(f"Clear lane and disconnect operator ready for {direction} at {speed:g}{arc} "
             f"for {seconds:g} s? Type AUTHORIZE: ").strip() != "AUTHORIZE":
        raise ValueError("Pulse canceled")
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = Node("physical_calibration_pulse")
    publisher = node.create_publisher(TwistStamped, "/cmd_vel_nav", 1)
    prepare = node.create_client(Trigger, "/physical_base/prepare_motion")
    stop = node.create_client(Trigger, "/physical_base/stop")
    monitor = node.create_client(GetState, "/collision_monitor/get_state")
    smoother = node.create_client(GetState, "/velocity_smoother/get_state")
    diagnostics = []
    if expected_control:
        node.create_subscription(String, "/physical/encoders",
                                 lambda msg: diagnostics.append(json.loads(msg.data)), 1)

    def call(client, request):
        if not client.wait_for_service(timeout_sec=2):
            raise RuntimeError(f"{client.srv_name} is unavailable")
        future = client.call_async(request)
        rclpy.spin_until_future_complete(node, future, timeout_sec=2)
        if not future.done():
            raise RuntimeError(f"{client.srv_name} did not answer")
        return future.result()

    def endpoints(query, topic):
        return {(endpoint.node_namespace, endpoint.node_name) for endpoint in query(topic)}

    def route_ready():
        owners = node.get_publishers_info_by_topic
        subscribers = node.get_subscriptions_info_by_topic
        # Check endpoint counts as well as names to catch duplicate processes.
        governed = endpoints(owners, "/cmd_vel_smoothed") == {("/", "physical_twist_governor")}
        if governed:
            if (len(owners(RAW_SMOOTHER)) != 1
                    or endpoints(owners, RAW_SMOOTHER) != {("/", "velocity_smoother")}
                    or ("/", "physical_twist_governor") not in endpoints(subscribers, RAW_SMOOTHER)):
                return False
        elif expected_control == FEEDBACK_PROFILE:
            return False
        return (len(owners("/cmd_vel")) == 1
                and endpoints(owners, "/cmd_vel") == {("/", "collision_monitor")}
                and len(owners("/cmd_vel_nav")) == 1
                and endpoints(owners, "/cmd_vel_nav") == {("/", node.get_name())}
                and len(owners("/cmd_vel_smoothed")) == 1
                and (governed or endpoints(owners, "/cmd_vel_smoothed") == {("/", "velocity_smoother")})
                and ("/", "velocity_smoother") in endpoints(subscribers, "/cmd_vel_nav")
                and ("/", "collision_monitor") in endpoints(subscribers, "/cmd_vel_smoothed")
                and ("/", "physical_base") in endpoints(subscribers, "/cmd_vel"))

    def send(magnitude):
        msg = TwistStamped()
        msg.header.stamp = node.get_clock().now().to_msg()
        msg.header.frame_id = "base_link"
        axis, sign = AXES[direction]
        if axis == "linear_mps":
            msg.twist.linear.x = sign * magnitude
            msg.twist.angular.z = yaw if magnitude else 0.0
        else:
            msg.twist.angular.z = sign * magnitude
        publisher.publish(msg)

    prepare_attempted = False
    try:
        discovery_deadline = time.monotonic() + 15.0
        while not (all(client.service_is_ready() for client in (stop, prepare, monitor, smoother))
                   and route_ready() and (diagnostics or not expected_control)):
            if time.monotonic() >= discovery_deadline:
                raise RuntimeError("ROS safety pipeline discovery timed out")
            rclpy.spin_once(node, timeout_sec=0.1)
        for client in (monitor, smoother):
            if call(client, GetState.Request()).current_state.id != State.PRIMARY_STATE_ACTIVE:
                raise RuntimeError(f"{client.srv_name} must report ACTIVE")
        if expected_control:
            observed = diagnostics[-1]
            if (observed.get("drive_control") != expected_control or not observed.get("motion_enabled")
                    or observed.get("error") or observed.get("encoder_hold")
                    or observed.get("autonomous_lease_active") or observed.get("motion_session_active")
                    or observed.get("encoder_snapshot", {}).get("state") != "DISARMED"
                    or observed.get("last_odom_age_ms") is None
                    or observed["last_odom_age_ms"] >= 150):
                raise RuntimeError("Unexpected controller, base fault, or active session; pulse refused")
        if recorder is not None:
            recorder.start(node, with_raw_smoother=expected_control == FEEDBACK_PROFILE)
        if not route_ready():
            raise RuntimeError("Velocity route changed before prepare")
        prepare_attempted = True
        response = call(prepare, Trigger.Request())
        if not response.success:
            raise RuntimeError(response.message)
        previous = time.monotonic()
        deadline = previous + seconds
        while time.monotonic() < deadline:
            owners = node.get_publishers_info_by_topic("/cmd_vel")
            nav_owners = node.get_publishers_info_by_topic("/cmd_vel_nav")
            if ([(ep.node_namespace, ep.node_name) for ep in owners] != [("/", "collision_monitor")]
                    or [(ep.node_namespace, ep.node_name) for ep in nav_owners] != [("/", node.get_name())]):
                raise RuntimeError("Velocity publisher changed during calibration")
            if recorder is not None:
                recorder.ensure_running()
            now = time.monotonic()
            if (now - previous) * 1e9 >= UPSTREAM_GAP_NS:
                raise RuntimeError("Upstream command gap reached 150 ms; stopping pulse")
            send(speed)
            previous = now
            time.sleep(0.05)
        for _ in range(10):
            send(0.0)
            time.sleep(0.05)
    finally:
        try:
            if prepare_attempted:
                send(0.0)
                try:
                    response = call(stop, Trigger.Request())
                except RuntimeError as exc:
                    raise RuntimeError("DISARM unconfirmed. Use the physical disconnect immediately.") from exc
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


def pulse(bag, direction, *, speed=None, seconds=None, yaw=0.0):
    from lidar_robot.odometry import signed_delta

    key, sign = AXES[direction]
    trace = []
    velocity_topics = {"/cmd_vel": [], "/cmd_vel_nav": [], "/cmd_vel_smoothed": []}
    topics = REQUIRED_TOPICS if speed is not None else {"/cmd_vel", "/physical/motion_trace"}
    if yaw:
        velocity_topics[RAW_SMOOTHER] = []
        topics = topics | {RAW_SMOOTHER}
    seen = set()
    for topic, message, recorded in records(bag, topics):
        seen.add(topic)
        if topic == "/physical/motion_trace":
            row = json.loads(message.data)
            if row["odometry"] is not None:
                trace.append(row)
        elif topic in velocity_topics:
            velocity_topics[topic].append((recorded, stamp_ns(message.header.stamp),
                                           message.twist.linear.x, message.twist.angular.z))
    if topics - seen:
        raise ValueError(f"Missing samples for {sorted(topics - seen)}")
    if speed is not None:
        verify_upstream_pulse(velocity_topics["/cmd_vel_nav"], direction, speed, seconds, yaw=yaw)
    final = velocity_topics["/cmd_vel"]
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
    if speed is not None:
        upstream = velocity_topics["/cmd_vel_nav"]
        last_nonzero = max(recorded for recorded, _, x, w in upstream if x or w)
        if zero + 50_000_000 < last_nonzero:
            raise ValueError("Final command stopped before the upstream pulse ended")
    if any(x != 0 or w != 0 for s, _, x, w in final if s > zero):
        raise ValueError("Final command was interrupted by zero or the bag contains multiple pulses")
    pulse_rows = [r for r in trace if first_command <= r["encoder_stamp_ns"] < zero]
    if speed is not None and any((r.get("encoder_poll_gap_ms") or 0) >= 150 for r in pulse_rows):
        raise ValueError("Encoder polling exceeded the motion freshness deadline")
    left_sign, right_sign = (sign, sign) if key == "linear_mps" else (-sign, sign)
    def paired_motion(row):
        odom = row["odometry"]
        return (sign * odom[key] > threshold and left_sign * odom["left_mps"] > 0.003
                and right_sign * odom["right_mps"] > 0.003)

    moving = next((row for i, row in enumerate(pulse_rows[:-2])
                   if all(map(paired_motion, pulse_rows[i:i + 3]))), None)
    drive = [r for r in trace if first_command <= r["trace_stamp_ns"] < zero
             and r.get("acknowledged_wire_duty") and any(r["acknowledged_wire_duty"])]
    if moving is None or not drive:
        raise ValueError(f"No sustained motion. Observed wire duties: "
                         f"{sorted({tuple(row['acknowledged_wire_duty']) for row in drive})}")
    plateau_end = zero
    if speed is not None:
        settled = [t for t, _, x, w in final if sign * (x if key == "linear_mps" else w) >= speed - 1e-6]
        if not settled:
            raise ValueError("Final velocity never reached the requested calibration speed")
        plateau_end = settled[-1]
    routed_yaw = None
    if yaw:
        routed_yaw = verify_curve(velocity_topics, sign * speed, yaw)
        late_curve = [row for row in pulse_rows if plateau_end - 200_000_000 <= row["encoder_stamp_ns"] <= plateau_end]
        if len(late_curve) < 3 or not all(map(paired_motion, late_curve[-3:])):
            raise ValueError("Both wheels must still roll at the end of the governed curve")
        if statistics.median(row["odometry"]["angular_rps"] for row in late_curve) * yaw <= 0:
            raise ValueError("The measured curve did not turn in the requested direction")
    post_assist = verify_post_assist(drive, pulse_rows, plateau_end, paired_motion)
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
    tail_rows = after[:stopped + 3]
    tail = [row["odometry"] for row in tail_rows]
    motion_rows = pulse_rows + tail_rows
    zero_ack = next((r["trace_stamp_ns"] for r in trace
                     if r["trace_stamp_ns"] > drive[-1]["trace_stamp_ns"]
                     and r.get("acknowledged_wire_duty") == [0, 0]), None)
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
    left_counts = signed_delta(final_counts["left_count"], initial_counts["left_count"])
    right_counts = signed_delta(final_counts["right_count"], initial_counts["right_count"])
    if left_sign * left_counts < 10 or -right_sign * right_counts < 10:
        raise ValueError("Both encoders must show net motion in their expected direction")
    controls = {r.get("drive_control", "open-loop") for r in pulse_rows}
    if len(controls) != 1:
        raise ValueError("Inconsistent drive profile during pulse")
    return {
        "direction": direction,
        "drive_control": controls.pop(),
        "post_assist": post_assist,
        "routed_yaw_rad_s": routed_yaw,
        "breakaway_wire_permille": duties[-1]["acknowledged_wire_duty"],
        "median_linear_mps": statistics.median(r["odometry"]["linear_mps"] for r in pulse_rows),
        "median_angular_rad_s": statistics.median(r["odometry"]["angular_rps"] for r in pulse_rows),
        "median_left_mps": left,
        "median_right_mps": right,
        "max_abs_linear_mps": max(abs(r["odometry"]["linear_mps"]) for r in motion_rows),
        "max_abs_angular_rad_s": max(abs(r["odometry"]["angular_rps"]) for r in motion_rows),
        "max_abs_wheel_mps": {
            side: max(abs(r["odometry"][f"{side}_mps"]) for r in motion_rows)
            for side in ("left", "right")
        },
        "peak_abs_wire_permille": max(max(map(abs, r["acknowledged_wire_duty"])) for r in drive),
        "moving_wheel_magnitude_imbalance_mps": moving_left - moving_right,
        "left_raw_encoder_delta": left_counts,
        "right_raw_encoder_delta": right_counts,
        "max_encoder_poll_gap_ms": max((r.get("encoder_poll_gap_ms") or 0 for r in pulse_rows), default=0),
        "command_stamp_to_ack_ms": (drive[0]["trace_stamp_ns"] - command_stamp) / 1e6,
        "command_stamp_to_motion_ms": (moving["encoder_stamp_ns"] - command_stamp) / 1e6,
        "zero_record_to_still_ms": (after[stopped]["encoder_stamp_ns"] - zero) / 1e6,
        "zero_ack_to_still_ms": ((after[stopped]["encoder_stamp_ns"] - zero_ack) / 1e6
                                 if zero_ack is not None and zero_ack <= after[stopped]["encoder_stamp_ns"]
                                 else None),
        "stopping_distance_m": max(math.hypot(p["x"] - initial["x"], p["y"] - initial["y"]) for p in tail),
        "stopping_yaw_rad": max(abs(math.remainder(p["yaw"] - initial["yaw"], math.tau)) for p in tail),
    }


def verify_post_assist(drive, pulse_rows, plateau_end, paired_motion):
    """Separate actual breakaway from motion sustained on ordinary duty."""
    assisted = [row for row in drive if row.get("startup_assist_applied")]
    if not assisted:
        return None
    ordinary = [row for row in drive if assisted[-1]["trace_stamp_ns"] < row["trace_stamp_ns"] <= plateau_end]
    late = []
    if ordinary:
        settled_ns = ordinary[0]["trace_stamp_ns"] + POST_ASSIST_SETTLE_NS
        late = [row for row in pulse_rows if settled_ns <= row["encoder_stamp_ns"] < plateau_end]
    error = "Startup assist was observed but both wheels did not sustain motion on ordinary duty"
    if len(late) < 3 or not all(map(paired_motion, late[-3:])):
        raise ValueError(error)
    last_paired = late[0]["encoder_stamp_ns"]
    paired_samples = 0
    for row in late:
        stamp = row["encoder_stamp_ns"]
        if stamp - last_paired >= MAX_UNPAIRED_NS:
            raise ValueError(error)
        if paired_motion(row):
            last_paired = stamp
            paired_samples += 1
    initial = [row["odometry"] for row in pulse_rows
               if assisted[0]["trace_stamp_ns"] <= row["encoder_stamp_ns"] < ordinary[0]["trace_stamp_ns"]]
    return {
        "assist_ack_count": len(assisted),
        "assist_wire_duties": sorted({tuple(row["acknowledged_wire_duty"]) for row in assisted}),
        "assist_peak_abs_linear_mps": max((abs(row["linear_mps"]) for row in initial), default=None),
        "assist_peak_abs_angular_rad_s": max((abs(row["angular_rps"]) for row in initial), default=None),
        "peak_abs_angular_rad_s_on_ordinary_duty": max(abs(row["odometry"]["angular_rps"]) for row in late),
        "ordinary_wire_duties": sorted({tuple(row["acknowledged_wire_duty"]) for row in ordinary}),
        "late_samples": len(late),
        "paired_samples": paired_samples,
        "median_left_mps": statistics.median(row["odometry"]["left_mps"] for row in late),
        "median_right_mps": statistics.median(row["odometry"]["right_mps"] for row in late),
        "median_angular_rad_s": statistics.median(row["odometry"]["angular_rps"] for row in late),
    }


def verify_curve(velocity_topics, linear, yaw):
    def plateau(topic):
        return [w for _, _, v, w in velocity_topics[topic] if math.isclose(v, linear, abs_tol=1e-6)]

    raw = plateau(RAW_SMOOTHER)
    governed = plateau("/cmd_vel_smoothed")
    final = plateau("/cmd_vel")
    if not any(math.isclose(w, yaw, abs_tol=1e-6) for w in raw):
        raise ValueError("Raw smoother never reached the requested curve")
    if (len(governed) < 3 or len(final) < 3 or not 0.0 < governed[-3] / yaw < 1.0
            or not all(math.isclose(w, governed[-3], abs_tol=1e-6) for w in governed[-3:] + final[-3:])):
        raise ValueError("The governed curve did not reach Collision Monitor and the final command unchanged")
    return final[-1]


def verify_upstream_pulse(rows, direction, speed, seconds, *, yaw=0.0):
    key, sign = AXES[direction]
    active = []
    stopped = False
    for _, stamp, linear, angular in rows:
        if linear == 0 and angular == 0:
            stopped |= bool(active)
            continue
        expected = (sign * speed, yaw) if key == "linear_mps" else (0, sign * speed)
        if stopped or (linear, angular) != expected:
            raise ValueError("Upstream recording contains an interrupted or unexpected pulse")
        active.append(stamp)
    if len(active) < 3 or not stopped or active[-1] - active[0] < (seconds - 0.11) * 1e9:
        raise ValueError("Upstream pulse is incomplete")
    if any(not 0 < b - a < UPSTREAM_GAP_NS for a, b in zip(active, active[1:])):
        raise ValueError("Upstream command gap reached 150 ms")


class Recorder:
    def __init__(self, run):
        self.run = run
        self.bag = run / "bag"
        self.name = f"calibration_recorder_{uuid4().hex}"
        self.process = None

    def start(self, node, *, with_raw_smoother=False):
        required = REQUIRED_TOPICS | ({RAW_SMOOTHER} if with_raw_smoother else set())
        with (self.run / "recorder.log").open("w") as log:
            self.process = subprocess.Popen(
                ["ros2", "bag", "record", "--node-name", self.name, "-o", str(self.bag),
                 "--topics", *sorted(BAG_TOPICS | required)],
                stdin=subprocess.DEVNULL, stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
        deadline = time.monotonic() + 15.0
        while time.monotonic() < deadline:
            self.ensure_running()
            if all(any(endpoint.node_name == self.name and endpoint.node_namespace == "/"
                       for endpoint in node.get_subscriptions_info_by_topic(topic))
                   for topic in required):
                return
            time.sleep(0.1)
        raise RuntimeError("Bag recorder failed to subscribe to every required topic")

    def ensure_running(self):
        if self.process.poll() is not None:
            raise RuntimeError("Bag recorder exited early; inspect recorder.log")

    def finish(self):
        if self.process is None:
            return
        self.ensure_running()
        os.killpg(self.process.pid, signal.SIGTERM)
        try:
            status = self.process.wait(timeout=8)
        except subprocess.TimeoutExpired:
            os.killpg(self.process.pid, signal.SIGKILL)
            self.process.wait(timeout=2)
            raise RuntimeError("Bag recorder exceeded shutdown deadline; recording rejected") from None
        if status != 0 or not (self.bag / "metadata.yaml").is_file():
            raise RuntimeError(f"Bag recorder did not seal the bag (exit {status})")


def write_receipt(path, row):
    pending = path.with_suffix(".tmp")
    pending.write_text(json.dumps(row, indent=2, allow_nan=False) + "\n")
    pending.replace(path)


def batch(directory, trials, seconds, drive_control, retest):
    directory.mkdir(parents=True, exist_ok=True)
    for item in trials:
        label, direction, magnitude, *angular = item.split(":")
        if len(angular) > 1:
            raise ValueError(f"Expected LABEL:DIRECTION:SPEED[:YAW], got {item}")
        speed = float(magnitude)
        yaw = float(angular[0]) if angular else 0.0
        if not label.isascii() or not label.replace("-", "").isalnum() or direction not in AXES:
            raise ValueError(f"Expected LABEL:DIRECTION:SPEED[:YAW], got {item}")
        settings = {"label": label, "direction": direction, "requested_speed": speed,
                    "requested_seconds": seconds, "drive_control": drive_control}
        if yaw:
            settings["requested_yaw_rad_s"] = yaw
        if not retest:
            for result_path in directory.glob(f"{label}-*/result.json"):
                data = json.loads(result_path.read_text())
                if (data.get("stop_confirmed") is True and all(data.get(k) == v for k, v in settings.items())
                        and data.get("requested_yaw_rad_s", 0.0) == yaw and (result_path.parent / "bag/metadata.yaml").is_file()):
                    print(f"{label}: already passed in {result_path.parent.name}", flush=True)
                    break
            else:
                result_path = None
            if result_path is not None:
                continue
        stamp = datetime.now(timezone.utc).strftime("%Y%m%dT%H%M%SZ")
        run = directory / f"{label}-{stamp}-{uuid4().hex[:8]}"
        run.mkdir()
        recorder = Recorder(run)
        print(f"{label}: recording to {run}", flush=True)
        stop_confirmed = False
        try:
            try:
                command_pulse(direction, speed, seconds, recorder, expected_control=drive_control, yaw=yaw)
                stop_confirmed = True
                time.sleep(0.4)  # Keep fresh telemetry after DISARM in the recording.
            finally:
                recorder.finish()
            result = pulse(recorder.bag, direction, speed=speed, seconds=seconds, yaw=yaw)
            if result["drive_control"] != drive_control:
                raise ValueError(f"Expected {drive_control}, recorded {result['drive_control']}")
            write_receipt(run / "result.json", {**result, **settings, "stop_confirmed": True})
        except (Exception, KeyboardInterrupt) as error:
            write_receipt(run / "failure.json", {**settings, "stop_confirmed": stop_confirmed,
                                                "failure": str(error) or type(error).__name__})
            raise
        print(f"{label}: passed. Results at {run / 'result.json'}", flush=True)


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
    from lidar_robot.wheel_feedback import FEEDBACK_PROFILE

    rows = [json.loads(path.read_text()) for path in results]
    directions = {row.get("direction") for row in rows}
    controls = {row.get("drive_control", "open-loop") for row in rows}
    control = "open-loop"
    if controls != {"open-loop"}:
        control = FEEDBACK_PROFILE
        for row in rows:
            profile = row.get("drive_control")
            pure = not row.get("requested_yaw_rad_s") and not row.get("routed_yaw_rad_s")
            retained = pure and (profile == "wheel-feedback-v4" or (
                profile == "wheel-feedback-v3" and row.get("direction") in ("left", "right")
                and row.get("requested_speed") == 0.08
            ))
            if profile != control and not retained:
                raise ValueError(f"Use {control} receipts or retained v4 pure axes and v3 low-speed turns")
            if row.get("stop_confirmed") is not True or "failure" in row:
                raise ValueError("Feedback draft requires passing batch receipts with confirmed STOP")
        pure_rows = [row for row in rows if not row.get("requested_yaw_rad_s")]
        if any(not any(row["direction"] == axis and row.get("requested_speed") == cap for row in pure_rows)
               for axis, cap in TOP_SPEED.items()):
            raise ValueError("Feedback draft needs passing loaded pulses at all four speed caps")
        if any(not any(row["direction"] == axis and row.get("requested_speed") == speed for row in pure_rows)
               for _, axis, speed in LOW_SPEED_TRIALS):
            raise ValueError("Feedback draft needs passing low-speed pulses in all four directions")
        if any(not any(row["drive_control"] == control and row["direction"] == "forward"
                       and row.get("requested_speed") == CURVE_SPEED
                       and row.get("requested_yaw_rad_s") == yaw and 0 < (row.get("routed_yaw_rad_s") or 0) / yaw < 1
                       for row in rows) for yaw in (-CURVE_YAW, CURVE_YAW)):
            raise ValueError("Feedback draft needs the two governed forward-curve receipts")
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
        applicable = [row for row in rows if row["direction"] == direction]
        if unit == "rad":
            sign = AXES[direction][1]
            applicable += [row for row in rows if (row.get("requested_yaw_rad_s") or 0) * sign > 0]
        observed = max(row[field] for row in applicable)
        bound = float(input(f"{direction} adopted stopping bound in {unit} "
                            f"(observed maximum {observed:.4f}, include uncertainty): "))
        if not math.isfinite(bound) or bound <= observed:
            raise ValueError(f"Adopted {direction} bound must exceed the observed maximum")
        profile[f"{direction}_stop_{unit}"] = bound
    profile["drive_control"] = control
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
    series = sub.add_parser("batch", help="record and validate an authorized pulse series")
    series.add_argument("directory", type=Path)
    series.add_argument("--trial", action="append", metavar="LABEL:DIRECTION:SPEED[:YAW]")
    series.add_argument("--seconds", type=float, default=1.0)
    series.add_argument("--drive-control", help="expected controller, defaults to the current feedback profile")
    series.add_argument("--retest", action="store_true")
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
        if args.command == "batch":
            from lidar_robot.wheel_feedback import FEEDBACK_PROFILE

            control = args.drive_control or FEEDBACK_PROFILE
            if control not in ("open-loop", FEEDBACK_PROFILE):
                raise ValueError(f"Expected open-loop or {FEEDBACK_PROFILE} drive control")
            presets = LOW_SPEED_TRIALS + tuple((axis, axis, speed) for axis, speed in TOP_SPEED.items())
            batch(args.directory, args.trial or [f"{label}:{axis}:{speed:g}" for label, axis, speed in presets],
                  args.seconds, control, args.retest)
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
