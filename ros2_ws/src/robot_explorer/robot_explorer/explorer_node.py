"""Frontier-based autonomous exploration node.

The explorer:
  1. reads the live SLAM map,
  2. finds and ranks reachable frontiers,
  3. waits for the best candidate to persist,
  4. validates the candidate with Nav2,
  5. sends one NavigateToPose goal,
  6. waits for that goal to finish,
  7. lets the map settle, then repeats.

Autonomous motion is disabled by default and must be enabled explicitly.
"""

from __future__ import annotations

import copy
import json
import math
import time

import rclpy
from rclpy.action import ActionClient
from rclpy.clock import Clock, ClockType
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import (
    DurabilityPolicy,
    QoSProfile,
    ReliabilityPolicy,
)
from rclpy.time import Time

from action_msgs.msg import GoalStatus
from geometry_msgs.msg import Point, PoseStamped
from nav2_msgs.action import BackUp, ComputePathToPose, NavigateToPose
from nav_msgs.msg import OccupancyGrid, Odometry, Path
from rcl_interfaces.msg import Log
from .tf_diagnostics import pose_fields, result_fields, stamp_ns, tf_snapshot
from lidar_robot.benchmark import BenchmarkLog
from lidar_robot.recovery_geometry import departure_heading, meaningful_displacement
from std_msgs.msg import Bool, String
from std_srvs.srv import Trigger
from tf2_ros import Buffer, TransformListener
from visualization_msgs.msg import Marker, MarkerArray

from lidar_robot.exploration import (
    GridMap,
    clear_frontier_start,
    evaluate_physical_frontiers,
    find_frontier_clusters,
    rank_frontiers,
)
from lidar_robot.axle_frontiers import clear_axle_pose, evaluate_axle_frontiers
from lidar_robot.recovery_geometry import AxleEnvelope


def _quaternion_to_yaw(q) -> float:
    return math.atan2(
        2.0 * (q.w * q.z + q.x * q.y),
        1.0 - 2.0 * (q.y * q.y + q.z * q.z),
    )


def _yaw_to_quaternion(yaw: float):
    half = yaw / 2.0
    return 0.0, 0.0, math.sin(half), math.cos(half)


class ExplorerNode(Node):
    SEARCHING = "SEARCHING"
    VALIDATING = "VALIDATING"
    NAVIGATING = "NAVIGATING"
    SETTLING = "SETTLING"
    WAITING_FOR_PHYSICAL_READY = "WAITING_FOR_PHYSICAL_READY"
    STOPPING = "STOPPING"
    COMPLETE = "COMPLETE"
    PHYSICAL_FAULT = "PHYSICAL_FAULT"
    TRAPPED = "TRAPPED"
    REVOKING = "REVOKING"

    def __init__(self) -> None:
        super().__init__("explorer")

        self.declare_parameter("autonomous", False)
        self.declare_parameter("benchmark_path", "")
        self.declare_parameter("benchmark_label", "")
        self._benchmark = None
        self.declare_parameter("benchmark_tf_diagnostics", False)
        self._tf_diagnostics = bool(self.get_parameter("benchmark_tf_diagnostics").value)
        self._attempt_id = 0
        self._diagnostic_odom_stamp = None
        self._diagnostic_plan = None

        self.declare_parameter("clearance_m", 0.18)
        self.declare_parameter("min_cluster_size", 5)
        self.declare_parameter("standoff_m", 0.20)
        self.declare_parameter("information_radius_m", 0.50)

        self.declare_parameter("decision_period_s", 1.0)
        self.declare_parameter("persistence_checks", 3)
        self.declare_parameter("candidate_tolerance_m", 0.20)

        self.declare_parameter("settle_time_s", 2.0)
        self.declare_parameter("failure_suppression_s", 20.0)
        self.declare_parameter("suppression_radius_m", 0.35)

        self.declare_parameter("completion_checks", 5)
        self.declare_parameter(
            "completion_max_known_growth_cells",
            5,
        )

        self._autonomous = bool(
            self.get_parameter("autonomous").value
        )

        prepare_service = self.declare_parameter("prepare_motion_service", "").value
        stop_service = self.declare_parameter("stop_motion_service", "").value
        if (prepare_service or stop_service) and not (self._autonomous and prepare_service and stop_service):
            raise ValueError("configure both motion services for autonomous mode")
        self._prepare_client = self.create_client(Trigger, prepare_service) if prepare_service else None
        self._stop_client = self.create_client(Trigger, stop_service) if stop_service else None
        self._motion_request = None
        self._shutting_down = False
        self._physical_nav_goal = None
        self._lease_token = None
        self._goal_accept_deadline = None
        self._lease_pub = None
        if self._prepare_client is not None:
            self._motion_timer = self.create_timer(0.05, self._poll_motion_request)

        self._clearance_m = float(
            self.get_parameter("clearance_m").value
        )
        self._min_cluster_size = int(
            self.get_parameter("min_cluster_size").value
        )
        self._standoff_m = float(
            self.get_parameter("standoff_m").value
        )
        self._information_radius_m = float(
            self.get_parameter("information_radius_m").value
        )

        decision_period_s = float(
            self.get_parameter("decision_period_s").value
        )
        self._persistence_checks = int(
            self.get_parameter("persistence_checks").value
        )
        self._candidate_tolerance_m = float(
            self.get_parameter("candidate_tolerance_m").value
        )

        self._settle_time_s = float(
            self.get_parameter("settle_time_s").value
        )
        self._failure_suppression_s = float(
            self.get_parameter("failure_suppression_s").value
        )
        self._suppression_radius_m = float(
            self.get_parameter("suppression_radius_m").value
        )

        self._completion_checks = int(
            self.get_parameter("completion_checks").value
        )
        self._completion_max_known_growth_cells = int(
            self.get_parameter(
                "completion_max_known_growth_cells"
            ).value
        )

        if self._persistence_checks < 1:
            raise ValueError("persistence_checks must be >= 1")

        if self._completion_checks < 1:
            raise ValueError("completion_checks must be >= 1")

        if self._completion_max_known_growth_cells < 0:
            raise ValueError(
                "completion_max_known_growth_cells must be >= 0"
            )

        map_qos = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )

        self._map = None

        self._complete_pub = self.create_publisher(
            Bool,
            "/exploration/complete",
            map_qos,
        )

        initial_complete = Bool()
        initial_complete.data = False
        self._complete_pub.publish(initial_complete)

        self._map_sub = self.create_subscription(
            OccupancyGrid,
            "/map",
            self._on_map,
            map_qos,
        )

        self._goal_pub = self.create_publisher(
            PoseStamped,
            "/exploration/goal_preview",
            10,
        )

        self._marker_pub = self.create_publisher(
            MarkerArray,
            "/exploration/markers",
            10,
        )

        self._tf_buffer = Buffer()
        self._tf_listener = TransformListener(
            self._tf_buffer,
            self,
        )

        self._readiness_topic = self.declare_parameter("readiness_topic", "").value
        revoke_service = self.declare_parameter("revoke_motion_service", "").value
        if bool(self._readiness_topic) != bool(revoke_service) or (
                self._readiness_topic and self._prepare_client is None):
            raise ValueError("runtime readiness requires prepare, stop and revoke services")
        self._directional_frontiers = self.declare_parameter("directional_frontiers", False).value
        self._directional_map = None
        self._directional_rejections = []
        self._directional_failures = 0
        self._transient_planning_failures = 0
        self._validation_deadline = None
        self._physical_snapshot = None
        self._readiness_wait_started = None
        self._evaluation_pub = None
        self._evaluation_stages = {}
        self._last_physical_evaluation_start = None
        self._revoke_client = None
        self._escape_odom = None
        self._escape_start = None
        self._failed_path = None
        self._recovery_rejection = None
        self._recovery_succeeded = False
        self._goal_dispatch_ns = 0
        self._alternate = None
        self._alternate_from = None
        axle_geometry = self.declare_parameter("axle_frontier_geometry", "").value
        self._axle_frontier_geometry = AxleEnvelope(*json.loads(axle_geometry)) if axle_geometry else None
        if self._readiness_topic:
            self._revoke_client = self.create_client(Trigger, revoke_service)
            self._lease_pub = self.create_publisher(String, "/physical/autonomous_keepalive", 1)
            self._lease_timer = self.create_timer(0.2, self._publish_goal_keepalive,
                                                  clock=Clock(clock_type=ClockType.STEADY_TIME))
            self._readiness_sub = self.create_subscription(
                String, self._readiness_topic, self._on_physical_readiness, 1)
            self._evaluation_pub = self.create_publisher(String, "/physical/frontier_timing", 10)
            self.create_subscription(String, "/physical/recovery", self._on_recovery_event, 10)
            self.create_subscription(Path, "/plan", self._on_physical_plan, 1)
            self._escape_odom_sub = self.create_subscription(Odometry, "/odom", self._on_escape_odom, 1)
            self._base_fault_sub = self.create_subscription(
                String, "/physical/base_fault", self._on_physical_base_fault, map_qos)

        self._path_client = ActionClient(
            self,
            ComputePathToPose,
            "/compute_path_to_pose",
        )

        self._nav_client = ActionClient(
            self,
            NavigateToPose,
            "/navigate_to_pose",
        )

        self._state = self.SEARCHING

        self._candidate_pose = None
        self._candidate_count = 0

        self._latched_goal = None

        # (world_x, world_y, monotonic_expiry)
        self._suppressed = []

        self._resume_after = 0.0
        self._last_summary = None

        self._completion_count = 0
        self._completion_map_stamp = None
        self._last_known_count = None
        self._last_completion_sample = None
        self._candidate_first_seen_ns = None

        benchmark_path = self.get_parameter("benchmark_path").value
        if self._tf_diagnostics and not benchmark_path:
            raise ValueError("benchmark_tf_diagnostics requires benchmark_path")
        if benchmark_path:
            if not self._autonomous:
                raise ValueError("benchmark_path requires autonomous:=true")
            metadata = {name: self.get_parameter(name).value for name in (
                "clearance_m", "min_cluster_size", "standoff_m", "information_radius_m",
                "decision_period_s", "persistence_checks", "candidate_tolerance_m",
                "settle_time_s", "failure_suppression_s", "suppression_radius_m",
                "completion_checks", "completion_max_known_growth_cells", "benchmark_label",
                "benchmark_tf_diagnostics", "use_sim_time")}
            self._benchmark = BenchmarkLog(benchmark_path, time.monotonic(), metadata)
            self._benchmark_odom = self.create_subscription(
                Odometry, "/odom", self._on_benchmark_odom, 100)

        if self._benchmark is not None or self._tf_diagnostics:
            self._decision_period_s = decision_period_s
            self._evaluate_due = time.monotonic() + decision_period_s
            self._last_evaluate_start = None

        if self._tf_diagnostics:
            self._diagnostic_timer = self.create_timer(1.0, lambda: self._diagnostic_snapshot())
            self._diagnostic_rosout = self.create_subscription(Log, "/rosout", self._on_diagnostic_log, 100)
            self._diagnostic_path = self.create_subscription(Path, "/plan", self._on_diagnostic_plan, 1)

        self._timer = self.create_timer(
            decision_period_s,
            self._evaluate_profiled if self._evaluation_pub is not None else
            self._evaluate_timed if self._benchmark is not None or self._tf_diagnostics else self._evaluate,
        )

        mode = "AUTONOMOUS" if self._autonomous else "DRY-RUN"
        if self._readiness_topic:
            mode = "PHYSICAL STARTUP"

        self.get_logger().info(
            f"Explorer ready in {mode} mode; "
            "waiting for /map and map->base_link TF"
        )

    def _observe(self, name, **fields):
        if self._benchmark is None:
            return
        try:
            if getattr(self, "_tf_diagnostics", False):
                fields.setdefault("attempt_id", self._attempt_id)
                fields.setdefault("ros_now_ns", self.get_clock().now().nanoseconds)
            self._benchmark.event(name, time.monotonic(), **fields)
        except Exception as exc:
            self.get_logger().error(f"Benchmark recording failed: {exc}")
            try:
                self._benchmark.stream.close()
            except OSError:
                pass
            self._benchmark = None

    def _set_state(self, state, reason):
        previous = self._state
        self._state = state
        if getattr(self, "_tf_diagnostics", False) and previous != state:
            self._observe("state_transition", previous=previous, state=state, reason=reason)

    def _evaluate_timed(self):
        started = time.monotonic()
        due = self._evaluate_due
        interval = None if self._last_evaluate_start is None else started - self._last_evaluate_start
        self._last_evaluate_start = started
        # Estimate the nominal periodic deadline, skipping elapsed periods.
        self._evaluate_due += max(1, math.floor((started - due) / self._decision_period_s) + 1) * self._decision_period_s
        try:
            self._evaluate()
        finally:
            self._observe("evaluator_timing", duration_s=time.monotonic() - started,
                          estimated_lateness_s=max(0.0, started - due), interval_s=interval,
                          state=self._state)

    def _physical_timing_event(self, event, **fields):
        if self._evaluation_pub is not None:
            self._evaluation_pub.publish(String(data=json.dumps({
                "event": event, "ros_now_ns": self.get_clock().now().nanoseconds,
                "attempt_id": self._attempt_id, **fields,
            })))

    def _on_diagnostic_plan(self, msg):
        if msg.poses:
            self._diagnostic_plan = {
                "frame_id": msg.header.frame_id, "stamp_ns": stamp_ns(msg.header.stamp),
                "endpoint_stamp_ns": stamp_ns(msg.poses[-1].header.stamp),
                "received_ros_ns": self.get_clock().now().nanoseconds}

    def _on_diagnostic_log(self, msg):
        if msg.level >= 30 and any(name in msg.name for name in (
                "controller_server", "bt_navigator", "slam_toolbox", "local_costmap", "global_costmap")):
            self._observe("nav2_log", logger=msg.name, level=msg.level,
                          source_stamp_ns=stamp_ns(msg.stamp), message=msg.msg)

    def _diagnostic_snapshot(self, requested_stamp_ns=None, reason="periodic"):
        if self._benchmark is None:
            return
        try:
            now = self.get_clock().now()
            def lookup(parent, child, when):
                return self._tf_buffer.lookup_transform(
                    parent, child, Time(nanoseconds=when, clock_type=now.clock_type))
            snapshot = tf_snapshot(lookup, now.nanoseconds,
                                   now.nanoseconds if requested_stamp_ns is None else requested_stamp_ns,
                                   self._diagnostic_odom_stamp, self._diagnostic_plan)
            self._observe("tf_snapshot", reason=reason, state=self._state, **snapshot)
        except Exception as exc:
            self._observe("diagnostic_error", error=str(exc))

    def _on_benchmark_odom(self, msg):
        if self._benchmark is not None:
            if self._tf_diagnostics:
                self._diagnostic_odom_stamp = stamp_ns(msg.header.stamp)
            stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
            self._benchmark.metrics.odometry(
                msg.pose.pose.position.x, msg.pose.pose.position.y, stamp)

    def finish_benchmark(self, outcome):
        if self._benchmark is not None:
            self._observe(outcome)
            if self._benchmark is not None:
                try:
                    self._benchmark.close(time.monotonic(), self._state)
                except Exception as exc:
                    self.get_logger().error(f"Benchmark summary failed: {exc}")
                finally:
                    self._benchmark = None

    def _on_map(self, msg: OccupancyGrid) -> None:
        self._map = msg

    @staticmethod
    def _world_to_grid(
        msg: OccupancyGrid,
        world_x: float,
        world_y: float,
    ) -> tuple[tuple[int, int], tuple[float, float]]:
        origin = msg.info.origin
        origin_yaw = _quaternion_to_yaw(origin.orientation)

        dx = world_x - origin.position.x
        dy = world_y - origin.position.y

        c = math.cos(origin_yaw)
        s = math.sin(origin_yaw)

        local_x = c * dx + s * dy
        local_y = -s * dx + c * dy

        resolution = msg.info.resolution
        x, y = math.floor(local_x / resolution), math.floor(local_y / resolution)
        return (x, y), (local_x - (x + 0.5) * resolution, local_y - (y + 0.5) * resolution)

    @staticmethod
    def _grid_to_world(
        msg: OccupancyGrid,
        cell: tuple[int, int],
    ) -> tuple[float, float]:
        gx, gy = cell

        local_x = (gx + 0.5) * msg.info.resolution
        local_y = (gy + 0.5) * msg.info.resolution

        origin = msg.info.origin
        origin_yaw = _quaternion_to_yaw(origin.orientation)

        c = math.cos(origin_yaw)
        s = math.sin(origin_yaw)

        return (
            origin.position.x + c * local_x - s * local_y,
            origin.position.y + s * local_x + c * local_y,
        )

    def _ranked_to_pose(
        self,
        msg: OccupancyGrid,
        ranked,
    ) -> PoseStamped:
        x, y = self._grid_to_world(
            msg,
            ranked.goal.cell,
        )

        origin_yaw = _quaternion_to_yaw(
            msg.info.origin.orientation
        )
        yaw = origin_yaw + ranked.goal.yaw_rad

        pose = PoseStamped()
        pose.header.frame_id = "map"
        pose.header.stamp = self.get_clock().now().to_msg()

        pose.pose.position.x = x
        pose.pose.position.y = y
        pose.pose.position.z = 0.0

        qx, qy, qz, qw = _yaw_to_quaternion(yaw)

        pose.pose.orientation.x = qx
        pose.pose.orientation.y = qy
        pose.pose.orientation.z = qz
        pose.pose.orientation.w = qw

        return pose

    def _fresh_pose(self, pose: PoseStamped) -> PoseStamped:
        fresh = copy.deepcopy(pose)
        fresh.header.stamp = self.get_clock().now().to_msg()
        return fresh

    def _poses_close(
        self,
        first: PoseStamped,
        second: PoseStamped,
    ) -> bool:
        dx = first.pose.position.x - second.pose.position.x
        dy = first.pose.position.y - second.pose.position.y

        return math.hypot(dx, dy) <= self._candidate_tolerance_m

    def _cleanup_suppressed(self) -> None:
        now = time.monotonic()

        self._suppressed = [
            item
            for item in self._suppressed
            if item[2] > now
        ]

    def _is_suppressed(self, pose: PoseStamped) -> bool:
        self._cleanup_suppressed()

        x = pose.pose.position.x
        y = pose.pose.position.y

        if self._directional_frontiers and any(
                math.hypot(x - rx, y - ry) <= 0.15 for rx, ry in self._directional_rejections):
            return True
        return any(
            math.hypot(x - sx, y - sy)
            <= self._suppression_radius_m
            for sx, sy, _ in self._suppressed
        )

    def _reset_candidate(self) -> None:
        self._candidate_pose = None
        self._candidate_count = 0

    def _on_escape_odom(self, msg):
        position = msg.pose.pose.position
        yaw = _quaternion_to_yaw(msg.pose.pose.orientation)
        pose = (position.x, position.y, yaw)
        if msg.header.frame_id == "odom" and msg.child_frame_id == "base_link" and all(map(math.isfinite, pose)):
            self._escape_odom = (pose, stamp_ns(msg.header.stamp))

    def _escape_pose(self):
        if self._escape_odom is not None:
            pose, stamp = self._escape_odom
            if 0 <= self.get_clock().now().nanoseconds - stamp < 500_000_000:
                return pose
        return None

    def _on_physical_plan(self, msg):
        if msg.header.frame_id == "map" and self._state == self.NAVIGATING:
            self._failed_path = self._path_points(msg)

    def _on_recovery_event(self, msg):
        try:
            event = json.loads(msg.data)
        except ValueError:
            return
        if (isinstance(event, dict) and self._state in (self.NAVIGATING, self.REVOKING)
                and isinstance(event.get("stamp_ns"), int) and event["stamp_ns"] >= self._goal_dispatch_ns):
            if event.get("event") == "rejected":
                self._recovery_rejection = event.get("reason")
            elif event.get("event") == "succeeded":
                self._recovery_succeeded = True

    @staticmethod
    def _path_points(path):
        return [(p.pose.position.x, p.pose.position.y) for p in path.poses]

    def _alternative_after_stop(self, end, *, returned_after_recovery=False):
        if (not returned_after_recovery and self._recovery_rejection not in ("no_safe_maneuver", "swept_obstruction")
                or end is None or not self._failed_path):
            return False
        if self._alternate_from and math.hypot(end[0] - self._alternate_from[0],
                                              end[1] - self._alternate_from[1]) < 0.10:
            return False
        try:
            t = self._tf_buffer.lookup_transform("map", "base_link", Time())
        except Exception:
            return False
        if not 0 <= self.get_clock().now().nanoseconds - stamp_ns(t.header.stamp) < 500_000_000:
            return False
        axle = t.transform.translation.x, t.transform.translation.y
        heading = departure_heading(self._failed_path, axle)
        if heading is None:
            return False
        self._alternate = axle, heading, time.monotonic() + 12.0
        self._alternate_from = end
        reason = "returned to the blocked departure after measured recovery" if returned_after_recovery else "swept recovery blocked"
        self._fail_latched_goal(f"{reason}; check a different departure after confirmed DISARM")
        return True

    def _enter_trapped(self, reason):
        self._alternate = None
        self._latched_goal = None
        self._reset_candidate()
        self._set_state(self.TRAPPED, reason)
        self._physical_timing_event("trapped", reason=reason)
        self.get_logger().error(f"TRAPPED after STOP/DISARM: {reason}. Inspect before restarting.")

    def _on_physical_readiness(self, msg):
        snapshot = json.loads(msg.data)
        self._physical_snapshot = snapshot

    def _on_physical_base_fault(self, msg):
        if self._state == self.PHYSICAL_FAULT:
            return
        self._lease_token = None
        self._alternate = None
        self._set_state(self.PHYSICAL_FAULT, "base_fault")
        self.get_logger().error(f"PHYSICAL BASE FAULT - RESTART REQUIRED: {msg.data}")
        self._latched_goal = None
        self._reset_candidate()
        if self._motion_request is not None:
            self._motion_request[1].cancel()
            self._motion_request = None
        self._request_motion(self._stop_client, self._on_fault_stop)
        if self._physical_nav_goal is not None:
            self._cancel_faulted_goal(self._physical_nav_goal)

    def _cancel_faulted_goal(self, goal_handle):
        try:
            goal_handle.cancel_goal_async()
        except Exception as exc:
            self.get_logger().warning(f"Faulted Nav2 goal cancellation unconfirmed: {exc}")

    def _on_fault_stop(self, success, message):
        if not success:
            self.get_logger().warning(f"Fault STOP/DISARM unconfirmed: {message}")

    def _physical_blockers(self):
        if not self._readiness_topic:
            return []
        snapshot = self._physical_snapshot
        if snapshot is None:
            return ["waiting for physical readiness monitor"]
        age_ns = self.get_clock().now().nanoseconds - snapshot["ros_now_ns"]
        if not 0 <= age_ns < 2_000_000_000:
            return ["physical readiness heartbeat expired"]
        return [] if snapshot["ready"] else snapshot["waiting"] or ["physical graph unready"]

    def _physical_graph_ready(self) -> bool:
        return not self._physical_blockers()

    def _evaluate_profiled(self):
        if not self._tf_diagnostics and self._evaluation_pub.get_subscription_count() == 0:
            self._evaluation_stages = None
            self._evaluate()
            return
        started = time.perf_counter()
        previous_start = self._last_physical_evaluation_start
        self._last_physical_evaluation_start = started
        self._evaluation_stages = {}
        if self._tf_diagnostics:
            self._evaluate_timed()
        else:
            self._evaluate()
        self._evaluation_pub.publish(String(data=json.dumps({
            "ros_now_ns": self.get_clock().now().nanoseconds, "state": self._state,
            "evaluate_s": time.perf_counter() - started,
            "evaluation_interval_s": None if previous_start is None else started - previous_start,
            "stages_s": self._evaluation_stages,
        })))

    def _frontier_stage(self, name, work, *args, **kwargs):
        if self._evaluation_pub is None or self._evaluation_stages is None:
            return work(*args, **kwargs)
        started = time.perf_counter()
        result = work(*args, **kwargs)
        self._evaluation_stages[name] = time.perf_counter() - started
        return result

    def _usable_frontiers(self, msg, ranked):
        usable = []
        for item in ranked:
            pose = self._ranked_to_pose(msg, item)
            if self._is_suppressed(pose):
                self._observe("suppressed_skip")
            else:
                usable.append((item, pose))
        return usable

    def _frontier_choices(self, msg, grid, robot_cell, robot_offset, grid_yaw, clusters, ranked):
        usable = self._usable_frontiers(msg, ranked)
        if not usable and self._axle_frontier_geometry is not None:
            axle_clusters, axle_ranked = evaluate_axle_frontiers(
                grid, robot_cell, grid_yaw, self._axle_frontier_geometry,
                min_cluster_size=self._min_cluster_size, standoff_m=self._standoff_m,
                information_radius_m=self._information_radius_m, stage=self._frontier_stage,
                offset_m=robot_offset)
            # Preserve unresolved circular frontiers when the heading search
            # finds none. Suppressing a goal is not evidence of completion.
            clusters = axle_clusters or clusters
            usable = self._usable_frontiers(msg, axle_ranked)
        return clusters, usable

    def _evaluate(self) -> None:
        if self._state in (self.COMPLETE, self.PHYSICAL_FAULT, self.TRAPPED):
            return
        if self._state == self.STOPPING:
            if self._motion_request is None:
                self._request_motion(self._stop_client, self._on_completion_stop)
            return

        if self._motion_request is not None or not self._physical_graph_ready():
            return

        if self._state in (
            self.VALIDATING,
            self.WAITING_FOR_PHYSICAL_READY,
            self.NAVIGATING,
            self.REVOKING,
        ):
            return

        if self._state == self.SETTLING:
            if time.monotonic() < self._resume_after:
                return

            self._set_state(self.SEARCHING, "settle_elapsed")
            self.get_logger().info(
                "Map settling period complete; searching again"
            )

        msg = self._map

        if msg is None:
            return

        try:
            transform = self._tf_buffer.lookup_transform(
                "map",
                "base_link",
                Time(),
            )
        except Exception:
            self._completion_count = 0
            return

        robot_x = transform.transform.translation.x
        robot_y = transform.transform.translation.y

        robot_cell, robot_offset = self._world_to_grid(
            msg,
            robot_x,
            robot_y,
        )

        grid = self._frontier_stage("occupancy_grid", lambda: GridMap(
            width=msg.info.width,
            height=msg.info.height,
            data=tuple(msg.data),
            resolution_m=msg.info.resolution,
        ))

        if not grid.in_bounds(*robot_cell):
            self._completion_count = 0
            self.get_logger().warning(
                f"Robot cell {robot_cell} is outside occupancy grid"
            )
            return

        if self._benchmark is not None and self._benchmark.metrics.started is None:
            self._observe("ready")

        if self._evaluation_pub is not None:
            clusters, ranked = evaluate_physical_frontiers(
                grid, robot_cell, clearance_m=self._clearance_m,
                min_cluster_size=self._min_cluster_size, standoff_m=self._standoff_m,
                information_radius_m=self._information_radius_m, stage=self._frontier_stage,
            )
            known_count = self._frontier_stage("known_cell_count", lambda: len(grid.data) - grid.data.count(-1))
        else:
            clusters = self._frontier_stage("find_frontier_clusters", find_frontier_clusters,
                grid,
                robot_cell,
                clearance_m=self._clearance_m,
                min_cluster_size=self._min_cluster_size,
            )

            ranked = self._frontier_stage("rank_frontiers", rank_frontiers,
                grid,
                robot_cell,
                clusters,
                clearance_m=self._clearance_m,
                standoff_m=self._standoff_m,
                information_radius_m=self._information_radius_m,
            )

            known_count = sum(value != -1 for value in msg.data)

        grid_yaw = (_quaternion_to_yaw(transform.transform.rotation)
                    - _quaternion_to_yaw(msg.info.origin.orientation))
        if self._directional_frontiers:
            old_map = self._directional_map
            if old_map is not None and (msg.info.origin != old_map.info.origin or msg.data != old_map.data):
                self._directional_rejections.clear()
            self._directional_map = msg
        clusters, usable = self._frontier_choices(
            msg, grid, robot_cell, robot_offset, grid_yaw, clusters, ranked)

        self._observe("evaluation", clusters=len(clusters), usable=len(usable),
                      known_cells=known_count, state=self._state)

        self._frontier_stage("publish_markers", self._publish_markers,
            msg,
            clusters,
            usable,
        )

        if not usable:
            if self._alternate:
                self._enter_trapped("no alternate frontier after geometric recovery rejected")
                return
            if self._directional_frontiers and self._directional_rejections and not self._suppressed:
                self._stop_after_planning("no usable frontier after directional route rejection")
                return
            if clusters:
                self._handle_no_usable_frontiers(len(clusters), known_count)
            else:
                self._confirm_completion_sample(
                    grid, robot_cell, stamp_ns(msg.header.stamp),
                    stamp_ns(transform.header.stamp), known_count, grid_yaw, robot_offset)
            return

        self._completion_count = 0
        self._last_known_count = known_count

        best, pose = usable[0]

        self._goal_pub.publish(pose)

        summary = (
            f"Frontiers={len(usable)}; "
            f"best=({pose.pose.position.x:.2f}, "
            f"{pose.pose.position.y:.2f}); "
            f"score={best.score:.1f}; "
            f"path={best.path_distance_m:.2f} m; "
            f"gain={best.information_gain_cells} cells"
        )

        if summary != self._last_summary:
            self.get_logger().info(summary)
            self._last_summary = summary

        if not self._autonomous:
            return

        if (
            self._candidate_pose is not None
            and self._poses_close(self._candidate_pose, pose)
        ):
            self._candidate_pose = pose
            self._candidate_count += 1
        else:
            if self._candidate_pose is not None:
                self._observe("candidate_replacement")
            self._candidate_pose = pose
            self._candidate_count = 1
            if self._evaluation_pub is not None:
                self._candidate_first_seen_ns = self.get_clock().now().nanoseconds

        self.get_logger().info(
            f"Candidate persistence "
            f"{self._candidate_count}/{self._persistence_checks}"
        )

        if self._candidate_count < self._persistence_checks:
            return

        self._attempt_id += 1
        self._observe("latched", x=pose.pose.position.x, y=pose.pose.position.y)
        self._latched_goal = copy.deepcopy(pose)
        self._physical_timing_event("frontier_latched", first_seen_ns=self._candidate_first_seen_ns)
        self._reset_candidate()

        self.get_logger().info(
            "Frontier persisted; latching goal "
            f"({pose.pose.position.x:.2f}, "
            f"{pose.pose.position.y:.2f})"
        )

        self._validate_latched_goal()

    def _confirm_completion_sample(self, grid, robot_cell, map_stamp, pose_stamp, known_count,
                                   grid_yaw=0.0, robot_offset=(0.0, 0.0)):
        age = self.get_clock().now().nanoseconds - pose_stamp
        geometry = getattr(self, "_axle_frontier_geometry", None)
        clear = (clear_axle_pose(grid, robot_cell, grid_yaw, geometry, offset_m=robot_offset)
                 if geometry is not None
                 else clear_frontier_start(grid, robot_cell, self._clearance_m))
        if not 0 <= age < 500_000_000 or not clear:
            self._completion_count = 0
            summary = "Completion blocked until the robot pose is fresh and has map clearance"
            if summary != self._last_summary:
                self.get_logger().warning(summary)
                self._last_summary = summary
            return
        if map_stamp <= 0 or (self._completion_map_stamp is not None
                              and map_stamp <= self._completion_map_stamp):
            return
        self._completion_map_stamp = map_stamp
        self._handle_no_usable_frontiers(0, known_count)

    def _handle_no_usable_frontiers(
        self,
        cluster_count: int,
        known_count: int,
    ) -> None:
        """Confirm exploration completion conservatively."""

        self._reset_candidate()
        self._cleanup_suppressed()

        # Frontiers still exist, but none is currently usable. This is not
        # completion: failed/suppressed candidates must be reconsidered.
        if cluster_count > 0:
            self._completion_count = 0
            self._last_known_count = known_count

            summary = (
                f"No usable frontiers; "
                f"clusters={cluster_count}; "
                "not declaring completion"
            )

            if summary != self._last_summary:
                self.get_logger().info(summary)
                self._last_summary = summary

            return

        # If a previously failed frontier is still under temporary
        # suppression, wait until its retry period expires.
        if self._suppressed:
            self._completion_count = 0
            self._last_known_count = known_count

            summary = (
                "No current frontier clusters, but failed "
                "frontiers are still awaiting retry"
            )

            if summary != self._last_summary:
                self.get_logger().info(summary)
                self._last_summary = summary

            return

        if self._evaluation_pub is not None:
            # Keep the original one-second completion sampling interval.
            now = time.monotonic()
            if self._last_completion_sample is not None and now - self._last_completion_sample < 1.0:
                return
            self._last_completion_sample = now

        if self._last_known_count is None:
            known_growth = 0
            self._completion_count = 1
        else:
            known_growth = abs(
                known_count - self._last_known_count
            )

            if (
                known_growth
                <= self._completion_max_known_growth_cells
            ):
                self._completion_count += 1
            else:
                self._completion_count = 1

        self._last_known_count = known_count

        summary = (
            "No reachable frontiers; "
            f"completion check "
            f"{self._completion_count}/"
            f"{self._completion_checks}; "
            f"known-space change={known_growth} cells"
        )

        if summary != self._last_summary:
            self.get_logger().info(summary)
            self._last_summary = summary

        if self._completion_count < self._completion_checks:
            return

        if self._stop_client is not None:
            self._set_state(self.STOPPING, "awaiting_motor_disarm")
            self._request_motion(self._stop_client, self._on_completion_stop)
            return

        self._publish_completion()

    def _publish_completion(self):
        self._set_state(self.COMPLETE, "completion_checks_passed")
        self.finish_benchmark("complete")

        complete = Bool()
        complete.data = True
        self._complete_pub.publish(complete)

        self.get_logger().info(
            "EXPLORATION COMPLETE: no persistent reachable "
            "frontiers and known map area is stable"
        )

    def _validate_latched_goal(self) -> None:
        if self._latched_goal is None:
            return

        if not self._path_client.wait_for_server(
            timeout_sec=0.0
        ):
            if self._directional_frontiers:
                self._directional_planning_error("ComputePathToPose server is not ready")
                return
            self.get_logger().warning("ComputePathToPose server is not ready")
            self._set_state(self.SETTLING, "planner_unavailable")
            self._observe("planner_unavailable")
            self._resume_after = time.monotonic() + 1.0
            return

        self._set_state(self.VALIDATING, "planner_request")

        request = ComputePathToPose.Goal()
        request.goal = self._fresh_pose(
            self._latched_goal
        )
        request.use_start = False
        if self._directional_frontiers:
            request.planner_id = "PhysicalFrontier"

        self.get_logger().info(
            "Validating frontier with Nav2 planner"
        )

        self._observe("planner_request")
        try:
            future = self._path_client.send_goal_async(request)
        except Exception as exc:
            if self._directional_frontiers:
                self._directional_planning_error(str(exc))
            else:
                self._fail_latched_goal(f"path request failed: {exc}")
            return
        self._validation_deadline = time.monotonic() + 2.0 if self._directional_frontiers else None
        attempt = self._attempt_id
        future.add_done_callback(lambda done: self._on_path_goal_response(done, attempt))

    def _on_path_goal_response(self, future, attempt) -> None:
        if self._state != self.VALIDATING or self._attempt_id != attempt:
            return
        try:
            goal_handle = future.result()
        except Exception as exc:
            if self._directional_frontiers:
                self._directional_planning_error(str(exc))
            else:
                self._fail_latched_goal(f"path request failed: {exc}")
            return
        if not goal_handle.accepted:
            if self._directional_frontiers:
                self._directional_planning_error("planner rejected path request")
            else:
                self._fail_latched_goal("planner rejected path request")
            return
        result_future = goal_handle.get_result_async()
        result_future.add_done_callback(
            lambda done: self._on_path_result(done)
            if self._state == self.VALIDATING and self._attempt_id == attempt else None
        )

    def _on_path_result(self, future) -> None:
        if self._state in (self.PHYSICAL_FAULT, self.TRAPPED):
            return
        self._validation_deadline = None
        try:
            wrapped = future.result()
        except Exception as exc:
            if self._directional_frontiers:
                self._directional_planning_error(str(exc))
            else:
                self._fail_latched_goal(f"path result failed: {exc}")
            return

        self._observe("planner_result", status=wrapped.status, **result_fields(wrapped.result))
        path = wrapped.result.path

        if (
            wrapped.status
            != GoalStatus.STATUS_SUCCEEDED
            or not path.poses
        ):
            if self._directional_frontiers:
                self._directional_planning_failed(wrapped.result)
            else:
                self._fail_latched_goal("Nav2 could not produce a usable path")
            return

        if self._alternate:
            axle, failed_heading, deadline = self._alternate
            heading = departure_heading(self._path_points(path), axle)
            if time.monotonic() >= deadline:
                self._enter_trapped("alternate path validation deadline expired")
                return
            if heading is None or abs(math.remainder(heading - failed_heading, math.tau)) < 0.60:
                self._fail_latched_goal("alternate frontier shares the blocked departure")
                return
            self._alternate = None
            self.get_logger().info("Accepted distinct alternate departure after confirmed DISARM")
        if self._directional_frontiers:
            returned = path.poses[-1]
            original = self._latched_goal.pose
            offset = math.hypot(returned.pose.position.x - original.position.x,
                                returned.pose.position.y - original.position.y)
            yaw_change = math.remainder(
                _quaternion_to_yaw(returned.pose.orientation) - _quaternion_to_yaw(original.orientation), math.tau)
            # Keep ordinary costmap rounding out of the dispatched goal.
            # Applying planner tolerance at each action would shorten the
            # route once during validation and a second time during Nav2.
            if offset > 0.080001 or abs(yaw_change) > 1e-5:
                self._latched_goal = copy.deepcopy(returned)
            self._directional_rejections.clear()
            self._directional_failures = 0
            self._transient_planning_failures = 0
        self.get_logger().info(
            f"Path validated with {len(path.poses)} poses"
        )

        if self._prepare_client is None:
            self._start_navigation()
        else:
            self._prepare_validated_goal()

    def _directional_planning_error(self, message):
        self._directional_planning_failed(
            ComputePathToPose.Result(error_code=ComputePathToPose.Result.TIMEOUT, error_msg=message))

    def _directional_planning_failed(self, result):
        self._validation_deadline = None
        code, reason = result.error_code, result.error_msg
        detail = f"Directional planner rejected path with code {code}, {reason}"
        self.get_logger().warning(detail)
        self._observe("failure", reason=detail, phase=self._state)
        self._directional_failures += 1
        if code in (ComputePathToPose.Result.NO_VALID_PATH, ComputePathToPose.Result.START_OCCUPIED,
                    ComputePathToPose.Result.GOAL_OCCUPIED):
            goal = self._latched_goal.pose.position
            self._directional_rejections.append((goal.x, goal.y))
            self._transient_planning_failures = 0
        else:
            self._transient_planning_failures += 1
        if self._transient_planning_failures >= 3 or self._directional_failures >= 6:
            self._stop_after_planning(detail)
            return
        self._latched_goal = None
        self._reset_candidate()
        self._set_state(self.SETTLING, "directional_validation_failed")
        self._resume_after = time.monotonic() + self._settle_time_s

    def _stop_after_planning(self, reason):
        self._alternate = None
        self._set_state(self.REVOKING, "awaiting_planning_stop")

        def stopped(success, message):
            if success:
                self._enter_trapped(reason)
            else:
                self._on_physical_base_fault(String(data=f"planning STOP/DISARM unconfirmed: {message}"))

        self._request_motion(self._stop_client, stopped)

    def _prepare_validated_goal(self):
        if not self._physical_graph_ready():
            self._wait_for_physical_ready()
        elif self._nav_client.server_is_ready():
            self._readiness_wait_started = None
            self._set_state(self.VALIDATING, "preparing_physical_goal")
            self._request_motion(self._prepare_client, self._on_motion_prepared)
        else:
            self._fail_latched_goal("NavigateToPose server is not ready")

    def _wait_for_physical_ready(self):
        if self._readiness_wait_started is None:
            self._readiness_wait_started = time.monotonic()
            self.get_logger().info("Keeping validated frontier while waiting for physical readiness")
        self._set_state(self.WAITING_FOR_PHYSICAL_READY, "physical_health_wait")

    def _advance_readiness_wait(self):
        blockers = self._physical_blockers()
        if not blockers:
            self._prepare_validated_goal()
        elif time.monotonic() - self._readiness_wait_started >= 3.0:
            self.get_logger().warning("Physical readiness unavailable for 3 s: " + ", ".join(blockers))
            self._readiness_wait_started = None
            self._latched_goal = None
            self._reset_candidate()
            self._set_state(self.SETTLING, "physical_health_timeout")
            self._resume_after = time.monotonic() + self._settle_time_s

    def _request_motion(self, client, done):
        if self._shutting_down:
            return
        if not client.service_is_ready():
            done(False, "service unavailable")
            return
        try:
            future = client.call_async(Trigger.Request())
        except Exception as exc:
            if client is self._prepare_client:
                self._revoke_prepared_motion()
            done(False, str(exc))
            return
        self._motion_request = (client, future, time.monotonic() + 2.0, done)

    def _poll_motion_request(self):
        if self._validation_deadline is not None and time.monotonic() >= self._validation_deadline:
            self._directional_planning_error("planner action response deadline expired")
        if self._alternate and time.monotonic() >= self._alternate[2]:
            self._enter_trapped("no distinct alternate path before the stationary planning deadline")
        if self._motion_request is None:
            if self._state == self.WAITING_FOR_PHYSICAL_READY and not self._shutting_down:
                self._advance_readiness_wait()
            return
        client, future, deadline, done = self._motion_request
        if not future.done() and time.monotonic() < deadline:
            return
        self._motion_request = None
        if not future.done():
            future.cancel()
            if client is self._prepare_client:
                # The server may have prepared despite a lost reply. Hold the
                # base before considering another frontier.
                self._revoke_prepared_motion()
            done(False, "service timed out")
            return
        try:
            response = future.result()
        except Exception as exc:
            if client is self._prepare_client:
                self._revoke_prepared_motion()
            done(False, str(exc))
            return
        done(response.success, response.message)

    def _on_motion_prepared(self, success, message):
        if not success:
            self._fail_latched_goal(f"physical motion preparation failed: {message}")
            return
        if self._lease_pub is not None:
            if len(message) != 32 or any(c not in "0123456789abcdef" for c in message):
                self._on_physical_base_fault(String(data="base preparation did not return a goal lease"))
                return
            self._lease_token = message
        self.get_logger().info("Physical motion prepared for frontier goal")
        self._start_navigation()

    def _publish_goal_keepalive(self):
        if self._lease_token is None or self._state != self.NAVIGATING:
            return
        if self._goal_accept_deadline is not None and time.monotonic() >= self._goal_accept_deadline:
            self._on_physical_base_fault(String(data="NavigateToPose acceptance timed out"))
            return
        if not self._nav_client.server_is_ready():
            self._on_physical_base_fault(String(data="NavigateToPose action server disappeared"))
            return
        self._lease_pub.publish(String(data=self._lease_token))

    def _on_completion_stop(self, success, message):
        if success:
            self.get_logger().info("Physical STOP/DISARM confirmed")
            self._publish_completion()
        else:
            self.get_logger().warning(f"Physical STOP/DISARM unconfirmed: {message}; retrying")

    def stop_on_shutdown(self):
        if self._stop_client is None or self._state == self.COMPLETE or not rclpy.ok():
            return
        self._shutting_down = True
        self._lease_token = None
        self._motion_request = None
        try:
            if self._stop_client.service_is_ready():
                future = self._stop_client.call_async(Trigger.Request())
                rclpy.spin_until_future_complete(self, future, timeout_sec=0.8)
        except Exception as exc:
            self.get_logger().warning(f"Shutdown STOP unconfirmed: {exc}")

    def _start_navigation(self) -> None:
        if self._shutting_down or self._state == self.PHYSICAL_FAULT:
            return
        if not self._physical_graph_ready():
            self._lease_token = None
            self._wait_for_physical_ready()
            self._request_motion(self._revoke_client, self._on_revocation_stop)
            return
        if self._latched_goal is None:
            self._set_state(self.SEARCHING, "no_latched_goal")
            return

        if not self._nav_client.wait_for_server(
            timeout_sec=0.0
        ):
            self._revoke_prepared_motion()
            self._fail_latched_goal(
                "NavigateToPose server is not ready"
            )
            return

        request = NavigateToPose.Goal()
        request.pose = self._fresh_pose(
            self._latched_goal
        )

        self._set_state(self.NAVIGATING, "navigation_request")

        self.get_logger().info(
            "Sending autonomous NavigateToPose goal "
            f"({request.pose.pose.position.x:.2f}, "
            f"{request.pose.pose.position.y:.2f})"
        )

        if self._tf_diagnostics:
            self._observe("navigation_start", goal=pose_fields(request.pose))
            self._diagnostic_snapshot(stamp_ns(request.pose.header.stamp), reason="navigation_start")
        self._observe("navigation_request")
        if self._lease_token is not None:
            self._goal_accept_deadline = time.monotonic() + 3.0
            self._publish_goal_keepalive()
            if self._state == self.PHYSICAL_FAULT:
                return
        if self._readiness_topic:
            self._escape_start = self._escape_pose()
            self._failed_path = None
            self._recovery_rejection = None
            self._recovery_succeeded = False
            self._goal_dispatch_ns = self.get_clock().now().nanoseconds
        try:
            future = self._nav_client.send_goal_async(request)
        except Exception:
            self._revoke_prepared_motion()
            raise
        self._physical_timing_event("navigate_to_pose_sent")
        future.add_done_callback(
            self._on_nav_goal_response
        )

    def _revoke_prepared_motion(self):
        self._lease_token = None
        if self._stop_client is not None:
            self._request_motion(self._stop_client, self._on_revocation_stop)

    def _on_revocation_stop(self, success, message):
        if not success:
            raise RuntimeError(f"Unable to revoke prepared physical motion: {message}")

    def _on_nav_goal_response(self, future) -> None:
        self._goal_accept_deadline = None
        try:
            goal_handle = future.result()
        except Exception as exc:
            if self._state == self.PHYSICAL_FAULT:
                return
            self._revoke_prepared_motion()
            self._fail_latched_goal(
                f"navigation request failed: {exc}"
            )
            return

        if self._state == self.PHYSICAL_FAULT:
            if goal_handle.accepted:
                self._cancel_faulted_goal(goal_handle)
            return
        if not goal_handle.accepted:
            self._end_navigation(lambda: self._fail_latched_goal("NavigateToPose rejected goal"))
            return

        self._observe("navigation_accepted")
        self.get_logger().info(
            "Autonomous navigation goal accepted"
        )

        if self._readiness_topic:
            self._physical_nav_goal = goal_handle
        result_future = goal_handle.get_result_async()
        result_future.add_done_callback(
            self._on_nav_result
        )

    def _on_nav_result(self, future) -> None:
        self._physical_nav_goal = None
        if self._state == self.PHYSICAL_FAULT:
            return
        try:
            wrapped = future.result()
        except Exception as exc:
            self._revoke_prepared_motion()
            self._fail_latched_goal(
                f"navigation result failed: {exc}"
            )
            return

        self._observe("navigation_result", status=wrapped.status, **result_fields(wrapped.result))
        self._physical_timing_event("navigate_to_pose_finished", status=wrapped.status)
        if self._tf_diagnostics:
            self._diagnostic_snapshot(reason="navigation_result")
        self._end_navigation(lambda: self._finish_nav_result(wrapped))

    def _end_navigation(self, after_disarm):
        self._lease_token = None
        if self._lease_pub is None:
            after_disarm()
            return
        self._set_state(self.REVOKING, "awaiting_goal_disarm")

        def revoked(success, message):
            if not success:
                self._on_physical_base_fault(String(data=f"goal STOP/DISARM unconfirmed: {message}"))
                return
            self.get_logger().info("Autonomous goal revoked; STOP/DISARM confirmed")
            after_disarm()

        self._request_motion(self._revoke_client, revoked)

    def _finish_nav_result(self, wrapped):
        if wrapped.status == GoalStatus.STATUS_SUCCEEDED:
            self._alternate_from = None
            if self._latched_goal is not None:
                x = self._latched_goal.pose.position.x
                y = self._latched_goal.pose.position.y

                self.get_logger().info(
                    "Exploration goal succeeded at "
                    f"({x:.2f}, {y:.2f})"
                )

            self._latched_goal = None
            self._set_state(self.SETTLING, "navigation_succeeded")
            self._resume_after = (
                time.monotonic()
                + self._settle_time_s
            )
            return

        error_code = getattr(wrapped.result, "error_code", "unknown")
        if self._readiness_topic:
            if error_code == BackUp.Result.COLLISION_AHEAD and self._alternative_after_stop(self._escape_pose()):
                return
            if error_code in (BackUp.Result.COLLISION_AHEAD, BackUp.Result.TIMEOUT,
                              BackUp.Result.TF_ERROR, BackUp.Result.UNKNOWN):
                self._enter_trapped(f"bounded physical recovery failed with code {error_code}")
                return
            end = self._escape_pose()
            if self._escape_start is None or end is None:
                self._enter_trapped("physical navigation failed with stale odometry")
                return
            if not meaningful_displacement(self._escape_start, end):
                if self._recovery_succeeded:
                    if self._alternative_after_stop(end, returned_after_recovery=True):
                        return
                    self._enter_trapped("bounded recovery moved but navigation returned without net progress")
                else:
                    self._enter_trapped("physical navigation and bounded recovery failed without measured motion")
                return

        self._fail_latched_goal(
            f"navigation failed with "
            f"status={wrapped.status}, "
            f"error_code={error_code}"
        )

    def _fail_latched_goal(self, reason: str) -> None:
        self._observe("failure", reason=reason, phase=self._state)
        self.get_logger().warning(
            f"Frontier goal failed: {reason}"
        )

        if self._latched_goal is not None:
            x = self._latched_goal.pose.position.x
            y = self._latched_goal.pose.position.y
            expires = time.monotonic() + self._failure_suppression_s
            if self._alternate:
                expires = max(expires, self._alternate[2])

            self._observe("suppression", x=x, y=y, expires=expires)
            self._suppressed.append(
                (
                    x,
                    y,
                    expires,
                )
            )

            self.get_logger().warning(
                f"Temporarily suppressing frontier near "
                f"({x:.2f}, {y:.2f}) for "
                f"{self._failure_suppression_s:.0f} s"
            )

        self._latched_goal = None
        self._reset_candidate()

        self._set_state(self.SETTLING, "goal_failure")
        self._resume_after = (
            time.monotonic()
            + self._settle_time_s
        )

    def _publish_markers(
        self,
        msg: OccupancyGrid,
        clusters,
        usable,
    ) -> None:
        if self._marker_pub.get_subscription_count() == 0:
            return
        markers = MarkerArray()

        clear = Marker()
        clear.action = Marker.DELETEALL
        markers.markers.append(clear)

        now = self.get_clock().now().to_msg()

        frontier_marker = Marker()
        frontier_marker.header.frame_id = "map"
        frontier_marker.header.stamp = now
        frontier_marker.ns = "frontiers"
        frontier_marker.id = 0
        frontier_marker.type = Marker.POINTS
        frontier_marker.action = Marker.ADD

        frontier_marker.scale.x = (
            msg.info.resolution * 0.8
        )
        frontier_marker.scale.y = (
            msg.info.resolution * 0.8
        )

        frontier_marker.color.r = 1.0
        frontier_marker.color.g = 0.5
        frontier_marker.color.b = 0.0
        frontier_marker.color.a = 0.9

        for cluster in clusters:
            for cell in cluster.cells:
                x, y = self._grid_to_world(
                    msg,
                    cell,
                )

                point = Point()
                point.x = x
                point.y = y
                point.z = 0.03

                frontier_marker.points.append(
                    point
                )

        markers.markers.append(frontier_marker)

        if usable:
            _, best_pose = usable[0]

            goal_marker = Marker()
            goal_marker.header.frame_id = "map"
            goal_marker.header.stamp = now
            goal_marker.ns = "goal_preview"
            goal_marker.id = 1
            goal_marker.type = Marker.ARROW
            goal_marker.action = Marker.ADD

            goal_marker.pose = best_pose.pose

            goal_marker.pose.position.z = 0.08

            goal_marker.scale.x = 0.30
            goal_marker.scale.y = 0.07
            goal_marker.scale.z = 0.07

            goal_marker.color.r = 0.0
            goal_marker.color.g = 1.0
            goal_marker.color.b = 0.0
            goal_marker.color.a = 1.0

            markers.markers.append(goal_marker)

        self._marker_pub.publish(markers)


def main(args=None) -> None:
    rclpy.init(args=args)

    node = ExplorerNode()

    outcome = "interrupted"
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    except Exception:
        outcome = "error"
        raise
    finally:
        node.stop_on_shutdown()
        node.finish_benchmark(outcome)
        node.destroy_node()

        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
