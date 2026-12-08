"""Physical-only sensor/TF checks and deferred Nav2 lifecycle activation."""

import json
import time

import rclpy
from nav_msgs.msg import OccupancyGrid, Odometry
from nav2_msgs.srv import ManageLifecycleNodes
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Bool, String
from std_srvs.srv import Trigger
from tf2_ros import Buffer, TransformException, TransformListener

from .tf_diagnostics import stamp_ns

_DYNAMIC_EDGES = (("odom", "base_link"), ("map", "odom"))
_EDGES = (*_DYNAMIC_EDGES, ("base_link", "laser"), ("map", "base_link"))


def localization_blockers(ages, edges, local_at_scan, map_received):
    """Return conditions which prevent starting Nav2 or preparing a goal."""
    waiting = []
    for sensor in ("scan", "odom"):
        stamp_age, receipt_age = ages.get(sensor, (None, None))
        if (stamp_age is None or not 0 <= stamp_age <= 1.0
                or not 0 <= receipt_age <= 1.0):
            waiting.append(f"/{sensor} fresh")
    for parent, child in _EDGES:
        edge = f"{parent}->{child}"
        if edge not in edges or (parent, child) in _DYNAMIC_EDGES and abs(edges[edge]) > 1.0:
            waiting.append(edge)
    if not local_at_scan:
        waiting.append("odom->laser at scan stamp")
    if not map_received:
        waiting.append("/map from SLAM")
    return waiting


class PhysicalReadiness(Node):
    def __init__(self):
        super().__init__("physical_readiness")
        manager = self.declare_parameter(
            "physical_nav_manager", "/lifecycle_manager_physical_navigation").value
        self._buffer = Buffer()
        self._tf_listener = TransformListener(self._buffer, self)
        self._map_received = False
        self._planner_warmed = not self.declare_parameter("require_planner_warmup", False).value
        self._detailed_timing = self.declare_parameter("detailed_timing", True).value
        if not self._planner_warmed:
            self.create_subscription(Bool, "/physical/planner_ready", self._on_planner_ready,
                                     QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self._map_sub = self.create_subscription(
            OccupancyGrid, "/map", self._on_map,
            QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self._startup = self.create_client(ManageLifecycleNodes, f"{manager}/manage_nodes")
        self._status = self.create_client(Trigger, f"{manager}/is_active")
        self._start_request = None
        self._startup_ok = False
        self._status_request = None
        self._active_until = 0.0
        self._samples = {}
        self._receipt_periods = {}
        self._summary = None
        self.ready = False
        self._publisher = self.create_publisher(String, "/physical/timing", 10)
        self._scan_sub = self.create_subscription(
            LaserScan, "/scan", lambda msg: self._sample("scan", msg), qos_profile_sensor_data)
        self._odom_sub = self.create_subscription(
            Odometry, "/odom", lambda msg: self._sample("odom", msg), qos_profile_sensor_data)
        self._timer = self.create_timer(1.0, self._tick)

    def _on_planner_ready(self, msg):
        self._planner_warmed = msg.data

    def _on_map(self, msg):
        self._map_received = (msg.header.frame_id == "map"
                              and msg.info.width > 0 and msg.info.height > 0)

    def _sample(self, name, msg):
        arrival = time.monotonic()
        previous = self._samples.get(name)
        if previous is not None:
            self._receipt_periods[name] = arrival - previous[1]
        self._samples[name] = (msg, arrival, self.get_clock().now().nanoseconds)

    def _lookup(self, parent, child, when, errors):
        try:
            return stamp_ns(self._buffer.lookup_transform(parent, child, when).header.stamp)
        except TransformException as exc:
            errors[f"{parent}->{child}"] = str(exc)
            return None

    def _update_lifecycle(self, localization_ready, monotonic_now):
        if self._start_request is None:
            if localization_ready and self._startup.service_is_ready():
                req = ManageLifecycleNodes.Request(command=ManageLifecycleNodes.Request.STARTUP)
                self._start_request = self._startup.call_async(req)
                self.get_logger().info("Physical scan, odom and SLAM TF ready; activating Nav2")
            return False

        if not self._startup_ok:
            if not self._start_request.done():
                return False
            self._startup_ok = self._start_request.result().success
            if not self._startup_ok:
                raise RuntimeError("Physical Nav2 lifecycle startup failed")

        if self._status_request is not None:
            pending, deadline = self._status_request
            if pending.done():
                self._active_until = monotonic_now + 3.0 if pending.result().success else 0.0
                self._status_request = None
            elif monotonic_now >= deadline:
                pending.cancel()
                self._status_request = None
                self._active_until = 0.0
        if self._status_request is None and self._status.service_is_ready():
            self._status_request = (self._status.call_async(Trigger.Request()), monotonic_now + 2.0)
        return monotonic_now < self._active_until

    def _tick(self):
        now = self.get_clock().now()
        monotonic_now = time.monotonic()
        latest = Time(clock_type=now.clock_type)
        latest_errors, scan_errors = {}, {}
        edge_stamps = {f"{parent}->{child}": self._lookup(parent, child, latest, latest_errors)
                       for parent, child in _EDGES}
        edge_ages = {edge: (now.nanoseconds - stamp) / 1e9
                     for edge, stamp in edge_stamps.items() if stamp is not None}
        stamps = {name: stamp_ns(msg.header.stamp) for name, (msg, _, _) in self._samples.items()}
        ages = {name: ((now.nanoseconds - stamps[name]) / 1e9, monotonic_now - arrival)
                for name, (_, arrival, _) in self._samples.items()}
        scan_stamp = stamps.get("scan")
        scan_tf = {}
        if scan_stamp:
            at_scan = Time(nanoseconds=scan_stamp, clock_type=now.clock_type)
            scan_edges = [*_EDGES, ("odom", "laser"), ("map", "laser")] if self._detailed_timing else (
                ("odom", "laser"),)
            scan_tf = {
                f"{parent}->{child}": self._lookup(parent, child, at_scan, scan_errors) is not None
                for parent, child in scan_edges
            }
        waiting = localization_blockers(
            ages, edge_ages, scan_tf.get("odom->laser", False), self._map_received)
        if not self._planner_warmed:
            waiting.append("directional geometry warmup")
        if not self._update_lifecycle(not waiting, monotonic_now):
            waiting.append("Nav2 active")
        self.ready = not waiting
        payload = {
            "ready": self.ready, "waiting": waiting, "ros_now_ns": now.nanoseconds,
            "message_age_s": {name: age for name, (age, _) in ages.items()},
            "last_receipt_age_s": {name: age for name, (_, age) in ages.items()},
            "latest_tf_age_s": edge_ages, "tf_available_at_scan_stamp": scan_tf,
        }
        if self._detailed_timing:
            payload.update({
                "message_stamp_ns": stamps,
                "receipt_period_s": self._receipt_periods,
                "message_age_at_receipt_s": {
                    name: (receipt_ns - stamps[name]) / 1e9
                    for name, (_, _, receipt_ns) in self._samples.items()
                },
                "latest_tf_stamp_ns": edge_stamps, "latest_tf_errors": latest_errors,
                "tf_errors_at_scan_stamp": scan_errors,
            })
            if scan_stamp:
                payload["driver_scan_time_s"] = self._samples["scan"][0].scan_time
                payload["latest_dynamic_tf_minus_scan_s"] = {
                    edge: (edge_stamps[edge] - scan_stamp) / 1e9
                    for edge in ("odom->base_link", "map->odom") if edge_stamps[edge] is not None
                }
        self._publisher.publish(String(data=json.dumps(payload)))
        summary = (("Physical graph ready: /scan, /odom, odom->base_link, base_link->laser, "
                    "SLAM /map, map->odom, map->base_link and Nav2 active; Explorer AUTONOMOUS")
                   if self.ready else "Waiting for physical readiness: " + ", ".join(waiting))
        if summary != self._summary:
            self.get_logger().info(summary)
            self._summary = summary


def main(args=None):
    rclpy.init(args=args)
    node = PhysicalReadiness()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
