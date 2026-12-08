import json
import tempfile
import time
import unittest
from pathlib import Path

from _bootstrap import REPO_ROOT  # noqa: F401
from lidar_robot.benchmark import Benchmark, BenchmarkLog


class BenchmarkTests(unittest.TestCase):
    def make(self):
        return Benchmark(10, {"suppression_radius_m": 0.35})

    def test_distance_only_during_run_and_no_duplicate_samples(self):
        b = self.make()
        b.odometry(100, 100, 0)
        b.event("ready", 12)
        b.odometry(0, 0, 1)
        b.odometry(3, 4, 2)
        b.odometry(99, 99, 2)
        b.odometry(float("nan"), 0, 3)
        b.event("complete", 20)
        b.odometry(6, 8, 4)
        r = b.summary(100, "COMPLETE")
        self.assertEqual(r["path_distance_m"], 5)
        self.assertEqual(r["elapsed_s"], 8)
        self.assertEqual(r["startup_s"], 2)
        self.assertEqual(r["odometry_samples"], 2)
        self.assertEqual(r["counts"]["invalid_odometry"], 1)
        self.assertEqual(r["outcome"], "complete")
        self.assertIsNone(b.event("interrupted", 100))

    def test_retry_requires_expired_nearby_failure(self):
        b = self.make()
        b.event("suppression", 11, x=1, y=2, expires=30)
        b.event("latched", 20, x=1, y=2)
        b.event("latched", 31, x=3, y=2)
        b.event("latched", 32, x=1.1, y=2)
        self.assertEqual(b.counts["retry"], 1)

    def test_planner_failure_is_not_navigation_failure(self):
        b = self.make()
        b.event("failure", 12, phase="VALIDATING", reason="empty path")
        b.event("navigation_result", 14, status=6)
        self.assertEqual(b.counts["failure_VALIDATING"], 1)
        self.assertEqual(b.counts["navigation_result_status_6"], 1)
        self.assertEqual(b.counts["navigation_request"], 0)

    def test_partial_run_and_exclusive_jsonl_output(self):
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "run.jsonl"
            log = BenchmarkLog(path, 10, {"suppression_radius_m": 0.35})
            with self.assertRaises(FileExistsError):
                BenchmarkLog(path, 10, {})
            log.event("interrupted", 15)
            log.close(15, "SEARCHING")
            rows = [json.loads(line) for line in path.read_text().splitlines()]
            self.assertEqual(rows[-1]["outcome"], "interrupted")
            self.assertIsNone(rows[-1]["elapsed_s"])
            self.assertIsNone(rows[-1]["coverage"])


class SupervisorObservationTests(unittest.TestCase):
    """Exercise actual completion/observer methods without importing ROS on macOS."""

    def node(self):
        import ast
        import copy
        import time
        from types import SimpleNamespace
        from unittest.mock import Mock

        path = REPO_ROOT / 'ros2_ws/src/robot_explorer/robot_explorer/explorer_node.py'
        tree = ast.parse(path.read_text())
        cls = next(n for n in tree.body if isinstance(n, ast.ClassDef))
        selected = {"_handle_no_usable_frontiers", "_confirm_completion_sample",
                    "_usable_frontiers", "_frontier_choices", "_frontier_stage",
                    "_observe", "finish_benchmark", "_set_state", "_evaluate_timed", "_publish_completion",
                    "_on_path_result", "_request_motion", "_poll_motion_request",
                    "_on_motion_prepared", "_on_completion_stop", "_revoke_prepared_motion",
                    "_physical_graph_ready", "_physical_blockers", "_evaluate", "_start_navigation",
                    "_prepare_validated_goal", "_wait_for_physical_ready", "_advance_readiness_wait",
                    "_on_revocation_stop", "_fail_latched_goal", "_on_physical_base_fault",
                    "_cancel_faulted_goal", "_on_fault_stop", "_on_nav_goal_response", "_on_nav_result",
                    "_publish_goal_keepalive", "_end_navigation", "_finish_nav_result", "_physical_timing_event",
                    "_cleanup_suppressed", "_is_suppressed", "_escape_pose", "_enter_trapped",
                    "_alternative_after_stop", "_on_recovery_event", "_path_points",
                    "_directional_planning_error", "_directional_planning_failed", "_stop_after_planning"}
        cls.body = [n for n in cls.body if isinstance(n, ast.Assign)
                    or isinstance(n, ast.FunctionDef) and n.name in selected]
        cls.bases = []
        module = ast.Module(body=[ast.ImportFrom(module='__future__',
                            names=[ast.alias(name='annotations')], level=0), cls], type_ignores=[])
        ast.fix_missing_locations(module)
        import math
        from lidar_robot.exploration import clear_frontier_start
        from lidar_robot.recovery_geometry import departure_heading, meaningful_displacement
        namespace = {"copy": copy, "json": json, "meaningful_displacement": meaningful_displacement, "departure_heading": departure_heading,
                     "Time": SimpleNamespace, "stamp_ns": lambda stamp: stamp, "time": time, "math": math, "Bool": SimpleNamespace,
                     "clear_frontier_start": clear_frontier_start,
                     "Trigger": SimpleNamespace(Request=SimpleNamespace), "String": SimpleNamespace,
                     "GoalStatus": SimpleNamespace(STATUS_SUCCEEDED=4),
                     "BackUp": SimpleNamespace(Result=SimpleNamespace(
                         UNKNOWN=710, TIMEOUT=711, TF_ERROR=712, COLLISION_AHEAD=714)),
                     "NavigateToPose": SimpleNamespace(Goal=SimpleNamespace),
                     "ComputePathToPose": SimpleNamespace(Result=type("Result", (SimpleNamespace,), dict(
                         TIMEOUT=207, NO_VALID_PATH=208, START_OCCUPIED=205, GOAL_OCCUPIED=206))),
                     "result_fields": lambda _: {},
                     "_quaternion_to_yaw": lambda orientation: orientation.yaw}
        exec(compile(module, str(path), 'exec'), namespace)
        node = namespace['ExplorerNode']()
        node._benchmark = None
        node._recovery_succeeded = False
        node._directional_frontiers = False
        node._directional_rejections = []
        node._directional_failures = 0
        node._transient_planning_failures = 0
        node._validation_deadline = None
        node._axle_frontier_geometry = None
        node._evaluation_pub = None
        node._last_completion_sample = None
        node._candidate_first_seen_ns = None
        node._stop_client = node._prepare_client = node._motion_request = None
        node._shutting_down = False
        node._physical_nav_goal = None
        node._lease_pub = node._lease_token = node._goal_accept_deadline = None
        node._tf_diagnostics = False
        node._readiness_topic = ""
        node._escape_odom = None
        node._escape_start = None
        node._failed_path = node._recovery_rejection = None
        node._alternate = node._alternate_from = None
        node._physical_snapshot = None
        node._readiness_wait_started = None
        node._revoke_client = Mock()
        node._latched_goal = None
        node._settle_time_s = 2
        node._failure_suppression_s = 20
        node.get_clock = Mock(return_value=SimpleNamespace(now=lambda: SimpleNamespace(nanoseconds=1_000_000_000)))
        node._nav_client = Mock()
        node._nav_client.server_is_ready.return_value = True
        node._reset_candidate = Mock()
        node._cleanup_suppressed = Mock()
        node.get_logger = Mock(return_value=Mock())
        node._suppressed = []
        node._completion_count = 0
        node._completion_map_stamp = None
        node._clearance_m = 0.18
        node._completion_checks = 5
        node._completion_max_known_growth_cells = 5
        node._last_known_count = None
        node._last_summary = None
        node._state = 'SEARCHING'
        node._complete_pub = Mock()
        return node

    def test_only_distinct_alternate_departure_can_resume_after_geometric_rejection(self):
        from types import SimpleNamespace as NS
        from unittest.mock import Mock

        node = self.node()
        node._recovery_rejection = "swept_obstruction"
        node._failed_path = [(0, 0), (0.4, 0), (0.8, 0)]
        node._tf_buffer = Mock()
        node._tf_buffer.lookup_transform.return_value = NS(
            header=NS(stamp=990_000_000), transform=NS(translation=NS(x=0, y=0)))
        self.assertTrue(node._alternative_after_stop((0, 0, 0)))
        def response(endpoint):
            points = [(0, 0), endpoint]
            path = NS(poses=[NS(pose=NS(position=NS(x=x, y=y))) for x, y in points])
            future = Mock()
            future.result.return_value = NS(status=4, result=NS(path=path))
            return future

        node._prepare_client = Mock()
        node._prepare_validated_goal = Mock()
        node._on_path_result(response((0.6, 0.03)))
        node._prepare_validated_goal.assert_not_called()
        self.assertIsNotNone(node._alternate)
        node._on_path_result(response((0.0, 0.6)))
        node._prepare_validated_goal.assert_called_once()
        self.assertFalse(node._alternative_after_stop((0.01, 0.01, 0.4)))
        node._recovery_rejection = "stale_scan"
        self.assertFalse(node._alternative_after_stop((0.2, 0, 0)))

    def test_suppressed_circular_goal_falls_back_without_hiding_unresolved_frontiers(self):
        from unittest.mock import Mock, patch

        node = self.node()
        node._ranked_to_pose = lambda _, item: item
        node._is_suppressed = lambda pose: pose == "failed"
        node._axle_frontier_geometry = object()
        node._min_cluster_size = 5
        node._standoff_m = 0.2
        node._information_radius_m = 0.5
        fallback = Mock(return_value=(("axle cluster",), ("failed", "alternate")))
        with patch.dict(node._frontier_choices.__func__.__globals__, evaluate_axle_frontiers=fallback):
            args = (None, object(), (0, 0), (0, 0), 0.0, ("circular cluster",))
            clusters, usable = node._frontier_choices(*args, ("failed",))
            self.assertEqual(clusters, ("axle cluster",))
            self.assertEqual(usable, [("alternate", "alternate")])

            fallback.return_value = (), ()
            clusters, usable = node._frontier_choices(*args, ("failed",))
            self.assertEqual(clusters, ("circular cluster",))
            self.assertEqual(usable, [])

            fallback.reset_mock()
            clusters, usable = node._frontier_choices(*args, ("primary",))
            self.assertEqual(usable, [("primary", "primary")])
            fallback.assert_not_called()

    def test_clusters_and_suppression_block_completion(self):
        node = self.node()
        for _ in range(10):
            node._handle_no_usable_frontiers(1, 100)
        self.assertEqual(node._state, 'SEARCHING')
        node._suppressed = [(1, 2, 30)]
        for _ in range(10):
            node._handle_no_usable_frontiers(0, 100)
        self.assertEqual(node._state, 'SEARCHING')
        node._complete_pub.publish.assert_not_called()

    def test_completion_requires_clear_localization_and_fresh_distinct_map_samples(self):
        from lidar_robot.exploration import GridMap

        node = self.node()
        node._completion_checks = 2
        blocked = GridMap(3, 1, (100, 0, 0))
        clear = GridMap(3, 1, (0, 0, 0))
        fresh_tf = 990_000_000
        for stamp in (1, 2, 3):
            node._confirm_completion_sample(blocked, (1, 0), stamp, fresh_tf, 3)
        self.assertEqual(node._completion_count, 0)
        node._confirm_completion_sample(clear, (1, 0), 4, fresh_tf, 3)
        node._confirm_completion_sample(clear, (1, 0), 4, fresh_tf, 3)
        self.assertEqual(node._completion_count, 1)
        node._confirm_completion_sample(clear, (1, 0), 5, 200_000_000, 3)
        self.assertEqual(node._completion_count, 0)
        node._confirm_completion_sample(clear, (1, 0), 5, fresh_tf, 3)
        node._confirm_completion_sample(clear, (1, 0), 6, fresh_tf, 3)
        self.assertEqual(node._state, node.COMPLETE)

    def test_completion_still_requires_stable_checks_and_writes_summary(self):
        from unittest.mock import Mock
        node = self.node()
        node._benchmark = Mock()
        for _ in range(4):
            node._handle_no_usable_frontiers(0, 100)
        self.assertEqual(node._state, 'SEARCHING')
        log = node._benchmark
        node._handle_no_usable_frontiers(0, 100)
        self.assertEqual(node._state, 'COMPLETE')
        log.event.assert_called_once()
        self.assertEqual(log.event.call_args.args[0], 'complete')
        log.close.assert_called_once()
        self.assertTrue(node._complete_pub.publish.call_args.args[0].data)

    def test_recording_failure_does_not_escape_control_callback(self):
        from unittest.mock import Mock
        node = self.node()
        node._benchmark = Mock()
        node._benchmark.event.side_effect = OSError('disk full')
        node._benchmark.stream.close.side_effect = OSError('disk full')
        node._observe('evaluation')
        self.assertIsNone(node._benchmark)

    def test_state_observation_preserves_transition_and_ignores_same_state(self):
        from unittest.mock import Mock
        node = self.node()
        node._tf_diagnostics = True
        node._observe = Mock()
        node._set_state('VALIDATING', 'planner_request')
        self.assertEqual(node._state, 'VALIDATING')
        node._observe.assert_called_once_with('state_transition', previous='SEARCHING',
                                             state='VALIDATING', reason='planner_request')
        node._set_state('VALIDATING', 'same')
        self.assertEqual(node._observe.call_count, 1)

    def test_evaluator_timing_observes_overrun_without_hiding_failure(self):
        from unittest.mock import Mock, patch
        node = self.node()
        node._decision_period_s = 1.
        node._evaluate_due = 9.
        node._last_evaluate_start = 7.
        node._observe = Mock()
        node._evaluate = Mock(side_effect=RuntimeError("original failure"))
        with patch('time.monotonic', side_effect=[10., 12.]):
            with self.assertRaisesRegex(RuntimeError, 'original failure'):
                node._evaluate_timed()
        node._observe.assert_called_once_with('evaluator_timing', duration_s=2.,
                                             estimated_lateness_s=1., interval_s=3., state='SEARCHING')
        self.assertEqual(node._evaluate_due, 11.)


class PhysicalExplorerServiceTests(unittest.TestCase):
    node = SupervisorObservationTests.node
    def validated_path(self, node):
        from concurrent.futures import Future
        from types import SimpleNamespace
        path_result = Future()
        path_result.set_result(SimpleNamespace(status=4, result=SimpleNamespace(
            path=SimpleNamespace(poses=[object()]))))
        node._on_path_result(path_result)

    def test_each_validated_frontier_waits_for_new_preparation(self):
        from concurrent.futures import Future
        from types import SimpleNamespace
        from unittest.mock import Mock
        node = self.node()
        node._prepare_client = Mock()
        node._start_navigation = Mock()
        for expected in (1, 2):
            reply = Future()
            node._prepare_client.call_async.return_value = reply
            self.validated_path(node)
            self.assertEqual(node._start_navigation.call_count, expected - 1)
            reply.set_result(SimpleNamespace(success=True, message="disarmed"))
            node._poll_motion_request()
            self.assertEqual(node._start_navigation.call_count, expected)
        self.assertEqual(node._prepare_client.call_async.call_count, 2)

    def health(self, node, ready):
        node._readiness_topic = "/physical/timing"
        node._physical_snapshot = dict(ros_now_ns=1_000_000_000, ready=ready,
                                       waiting=[] if ready else ["map->base_link"])

    def test_strict_startup_and_transient_health_loss_keep_the_validated_goal(self):
        from concurrent.futures import Future
        from types import SimpleNamespace
        from unittest.mock import Mock

        node = self.node()
        node._readiness_topic = "/physical/timing"
        node._prepare_client = Mock()
        node._start_navigation = Mock()
        goal = node._latched_goal = object()
        node._evaluate()  # Cannot enter frontier evaluation before a healthy heartbeat.
        self.health(node, False)
        self.validated_path(node)
        self.assertEqual(node._state, node.WAITING_FOR_PHYSICAL_READY)
        node._poll_motion_request()
        node._prepare_client.call_async.assert_not_called()
        self.assertIs(node._latched_goal, goal)
        self.assertEqual(node._suppressed, [])

        response = Future()
        node._prepare_client.call_async.return_value = response
        self.health(node, True)
        node._poll_motion_request()
        node._prepare_client.call_async.assert_called_once()
        node._start_navigation.assert_not_called()
        response.set_result(SimpleNamespace(success=True, message="prepared"))
        node._poll_motion_request()
        self.assertIs(node._latched_goal, goal)
        node._start_navigation.assert_called_once()

    def test_expired_ready_heartbeat_cannot_authorize_preparation(self):
        from types import SimpleNamespace
        from unittest.mock import Mock

        node = self.node()
        node._prepare_client = Mock()
        node._latched_goal = object()
        self.health(node, True)
        node.get_clock.return_value.now = lambda: SimpleNamespace(nanoseconds=3_100_000_000)
        self.validated_path(node)
        self.assertEqual(node._state, node.WAITING_FOR_PHYSICAL_READY)
        node._prepare_client.call_async.assert_not_called()

    def test_sustained_health_loss_does_not_suppress_frontier(self):
        from unittest.mock import Mock, patch

        node = self.node()
        node._prepare_client = Mock()
        node._latched_goal = object()
        self.health(node, False)
        with patch("time.monotonic", return_value=10.0):
            self.validated_path(node)
        with patch("time.monotonic", return_value=13.01):
            node._poll_motion_request()
        self.assertEqual(node._state, node.SETTLING)
        self.assertIsNone(node._latched_goal)
        self.assertEqual(node._suppressed, [])
        node._prepare_client.call_async.assert_not_called()
        node.get_logger().warning.assert_called_with(
            "Physical readiness unavailable for 3 s: map->base_link")

    def test_health_lost_after_prepare_revokes_and_waits(self):
        from concurrent.futures import Future
        from types import SimpleNamespace
        from unittest.mock import Mock

        node = self.node()
        node._prepare_client = Mock()
        prepared, revoked = Future(), Future()
        node._prepare_client.call_async.return_value = prepared
        node._revoke_client.call_async.return_value = revoked
        goal = node._latched_goal = object()
        self.health(node, True)
        self.validated_path(node)
        self.health(node, False)
        prepared.set_result(SimpleNamespace(success=True, message="prepared"))
        node._poll_motion_request()
        node._revoke_client.call_async.assert_called_once()
        node._nav_client.send_goal_async.assert_not_called()
        self.assertIs(node._latched_goal, goal)
        self.assertEqual(node._state, node.WAITING_FOR_PHYSICAL_READY)
        self.assertEqual(node._suppressed, [])

        self.health(node, True)
        node._poll_motion_request()
        self.assertEqual(node._prepare_client.call_async.call_count, 1)
        revoked.set_result(SimpleNamespace(success=True, message="DISARM acknowledged"))
        node._poll_motion_request()
        node._prepare_client.call_async.return_value = Future()
        node._poll_motion_request()
        self.assertEqual(node._prepare_client.call_async.call_count, 2)

    def test_real_path_failure_still_suppresses(self):
        from concurrent.futures import Future
        from types import SimpleNamespace

        node = self.node()
        node._latched_goal = SimpleNamespace(pose=SimpleNamespace(
            position=SimpleNamespace(x=1.0, y=2.0)))
        reply = Future()
        reply.set_result(SimpleNamespace(status=6, result=SimpleNamespace(
            path=SimpleNamespace(poses=[]))))
        node._on_path_result(reply)
        self.assertEqual(node._suppressed[0][:2], (1.0, 2.0))
        self.assertEqual(node._state, node.SETTLING)

    def test_preparation_rejection_never_sends_navigation(self):
        from concurrent.futures import Future
        from types import SimpleNamespace
        from unittest.mock import Mock
        node = self.node()
        node._prepare_client = Mock()
        node._start_navigation = Mock()
        node._fail_latched_goal = Mock()
        reply = Future()
        node._prepare_client.call_async.return_value = reply
        self.validated_path(node)
        reply.set_result(SimpleNamespace(success=False, message="operator hold"))
        node._poll_motion_request()
        node._fail_latched_goal.assert_called_once_with("physical motion preparation failed: operator hold")
        node._start_navigation.assert_not_called()

    def test_physical_completion_keeps_one_second_samples(self):
        from unittest.mock import Mock, patch

        node = self.node()
        node._evaluation_pub = Mock()
        for step in range(9):
            with patch.object(time, "monotonic", return_value=step * 0.5):
                node._handle_no_usable_frontiers(0, 100)
            self.assertEqual(node._completion_count, step // 2 + 1)
            if step < 8:
                node._complete_pub.publish.assert_not_called()
        node._complete_pub.publish.assert_called_once()

    def test_physical_suppression_blocks_immediate_frontier_retry(self):
        from types import SimpleNamespace
        from unittest.mock import patch

        node = self.node()
        node._cleanup_suppressed = type(node)._cleanup_suppressed.__get__(node)
        node._failure_suppression_s = 9.0
        node._suppression_radius_m = 0.35
        node._latched_goal = SimpleNamespace(pose=SimpleNamespace(
            position=SimpleNamespace(x=1.0, y=2.0)))
        nearby = SimpleNamespace(pose=SimpleNamespace(position=SimpleNamespace(x=1.0, y=2.1)))
        with patch.object(time, "monotonic", return_value=100.0):
            node._fail_latched_goal("blocked")
        with patch.object(time, "monotonic", return_value=108.9):
            node._cleanup_suppressed()
            self.assertTrue(node._is_suppressed(nearby))
        with patch.object(time, "monotonic", return_value=109.1):
            node._cleanup_suppressed()
            self.assertFalse(node._is_suppressed(nearby))

    def test_completion_waits_for_an_acknowledged_stop(self):
        from concurrent.futures import Future
        from types import SimpleNamespace
        from unittest.mock import Mock
        node = self.node()
        node._stop_client = Mock()
        reply = Future()
        node._stop_client.call_async.return_value = reply
        for _ in range(5):
            node._handle_no_usable_frontiers(0, 100)
        node._stop_client.call_async.assert_called_once()
        node._complete_pub.publish.assert_not_called()
        reply.set_result(SimpleNamespace(success=False, message="unconfirmed"))
        node._poll_motion_request()
        self.assertEqual(node._state, node.STOPPING)
        node._complete_pub.publish.assert_not_called()

        reply = Future()
        node._stop_client.call_async.return_value = reply
        node._request_motion(node._stop_client, node._on_completion_stop)
        reply.set_result(SimpleNamespace(success=True, message="disarmed"))
        node._poll_motion_request()
        self.assertEqual(node._state, node.COMPLETE)
        self.assertTrue(node._complete_pub.publish.call_args.args[0].data)

    def test_hard_base_fault_terminates_settling_and_blocks_late_callbacks(self):
        from concurrent.futures import Future
        from types import SimpleNamespace
        from unittest.mock import Mock

        node = self.node()
        node._state = node.SETTLING
        node._stop_client = Mock()
        node._prepare_client = Mock()
        goal = node._physical_nav_goal = Mock()
        node._stop_client.call_async.return_value = Future()
        node._motion_request = (node._prepare_client, Future(), 10, Mock())
        old_prepare = node._motion_request[1]
        node._latched_goal = object()
        node._on_physical_base_fault(SimpleNamespace(data="serial write: Write timeout"))
        self.assertEqual(node._state, node.PHYSICAL_FAULT)
        self.assertIsNone(node._latched_goal)
        self.assertTrue(old_prepare.cancelled())
        goal.cancel_goal_async.assert_called_once()
        node._stop_client.call_async.assert_called_once()
        node.get_logger().error.assert_called_with(
            "PHYSICAL BASE FAULT - RESTART REQUIRED: serial write: Write timeout")

        late = Future()
        late_goal = Mock(accepted=True)
        late.set_result(late_goal)
        node._on_nav_goal_response(late)
        late_goal.cancel_goal_async.assert_called_once()
        node._on_nav_result(late)
        node._evaluate()
        self.validated_path(node)
        node._start_navigation()
        self.assertEqual(node._state, node.PHYSICAL_FAULT)
        node._prepare_client.call_async.assert_not_called()
        node._nav_client.send_goal_async.assert_not_called()

    def test_prepare_ack_starts_goal_heartbeat_before_sending_navigation(self):
        from concurrent.futures import Future
        from types import SimpleNamespace
        from unittest.mock import Mock

        node = self.node()
        node._lease_pub = Mock()
        node._revoke_client = Mock()
        node._prepare_client = Mock()
        node._fresh_pose = lambda pose: pose
        node._latched_goal = SimpleNamespace(pose=SimpleNamespace(
            position=SimpleNamespace(x=1.0, y=2.0)))
        prep = Future()
        node._prepare_client.call_async.return_value = prep
        self.validated_path(node)
        node._lease_pub.publish.assert_not_called()
        node._nav_client.send_goal_async.assert_not_called()
        pending = Mock()

        def send(_goal):
            self.assertEqual(node._lease_pub.publish.call_args.args[0].data, "b" * 32)
            return pending

        node._nav_client.send_goal_async.side_effect = send
        prep.set_result(SimpleNamespace(success=True, message="b" * 32))
        node._poll_motion_request()
        node._nav_client.send_goal_async.assert_called_once()
        self.assertEqual(node._state, node.NAVIGATING)

    def test_directional_validation_keeps_grid_rounding_out_of_dispatched_goal(self):
        from concurrent.futures import Future
        from types import SimpleNamespace
        from unittest.mock import Mock

        def stamped(x, yaw):
            return SimpleNamespace(pose=SimpleNamespace(
                position=SimpleNamespace(x=x, y=0.0), orientation=SimpleNamespace(yaw=yaw)))

        for endpoint, expected in ((stamped(0.94, 0.3), 1.0), (stamped(0.82, 0.2), 0.82)):
            node = self.node()
            node._directional_frontiers = True
            node._latched_goal = stamped(1.0, 0.3)
            node._prepare_client = Mock()
            node._prepare_validated_goal = Mock()
            reply = Future()
            reply.set_result(SimpleNamespace(status=4, result=SimpleNamespace(
                path=SimpleNamespace(poses=[endpoint]))))
            node._on_path_result(reply)
            node._prepare_validated_goal.assert_called_once()
            self.assertEqual(node._latched_goal.pose.position.x, expected)

    def test_directional_rejection_and_transient_retries_stop_without_preparing(self):
        from types import SimpleNamespace
        from unittest.mock import Mock

        node = self.node()
        node._directional_frontiers = True
        node._stop_client = Mock()
        node._request_motion = Mock()
        rejected = SimpleNamespace(pose=SimpleNamespace(position=SimpleNamespace(x=-1.41, y=-0.23)))
        node._latched_goal = rejected
        node._directional_planning_failed(SimpleNamespace(error_code=208, error_msg="no directional route"))
        self.assertTrue(node._is_suppressed(rejected))
        node._request_motion.assert_not_called()

        for _ in range(3):
            node._directional_planning_error("global costmap unavailable")
        client, stopped = node._request_motion.call_args.args
        self.assertIs(client, node._stop_client)
        self.assertEqual(node._state, node.REVOKING)
        stopped(True, "STOP/DISARM confirmed")
        self.assertEqual(node._state, node.TRAPPED)
        self.assertEqual(node._directional_rejections, [(-1.41, -0.23)])

    def test_physical_stationary_goal_failure_traps_only_after_stop_ack(self):
        from concurrent.futures import Future
        from types import SimpleNamespace
        from unittest.mock import Mock

        node = self.node()
        node._lease_pub = Mock()
        node._lease_token = "active"
        node._readiness_topic = "/physical/timing"
        node._escape_start = (1.0, 2.0, 0.0)
        node._escape_odom = ((1.0, 2.0, 0.0), 1_000_000_000)
        reply = Future()
        node._revoke_client.call_async.return_value = reply
        action = Future()
        action.set_result(SimpleNamespace(status=6, result=SimpleNamespace(error_code=1)))
        node._on_nav_result(action)
        self.assertEqual(node._state, node.REVOKING)
        self.assertIsNone(node._lease_token)
        reply.set_result(SimpleNamespace(success=True, message="STOP/DISARM confirmed"))
        node._poll_motion_request()
        self.assertEqual(node._state, node.TRAPPED)
        node._evaluate()
        node._nav_client.send_goal_async.assert_not_called()
        node._complete_pub.publish.assert_not_called()

    def test_measured_retreat_followed_by_return_to_start_checks_a_different_departure(self):
        from types import SimpleNamespace
        from unittest.mock import Mock

        node = self.node()
        node._readiness_topic = "/physical/timing"
        node._state = node.NAVIGATING
        node._goal_dispatch_ns = 1
        node._escape_start = (1.0, 2.0, 0.0)
        node._escape_pose = lambda: node._escape_start
        node._alternative_after_stop = Mock(return_value=True)
        node._on_recovery_event(SimpleNamespace(data=json.dumps({
            "event": "succeeded", "stamp_ns": 2, "maneuver": "reverse", "distance_m": 0.15,
        })))
        node._finish_nav_result(SimpleNamespace(status=6, result=SimpleNamespace(error_code=1)))
        node._alternative_after_stop.assert_called_once_with(node._escape_start, returned_after_recovery=True)
        self.assertNotEqual(node._state, node.TRAPPED)

    def test_geometry_recovery_failure_traps_after_disarm_even_if_navigation_moved(self):
        from concurrent.futures import Future
        from types import SimpleNamespace
        from unittest.mock import Mock

        node = self.node()
        node._lease_pub = Mock()
        node._lease_token = "active"
        node._readiness_topic = "/physical/timing"
        node._escape_start = (1.0, 2.0, 0.0)
        node._escape_odom = ((1.3, 2.0, 0.0), 1_000_000_000)
        reply = Future()
        node._revoke_client.call_async.return_value = reply
        action = Future()
        action.set_result(SimpleNamespace(status=6, result=SimpleNamespace(error_code=714)))
        node._on_nav_result(action)
        self.assertEqual(node._state, node.REVOKING)
        reply.set_result(SimpleNamespace(success=True, message="STOP/DISARM confirmed"))
        node._poll_motion_request()
        self.assertEqual(node._state, node.TRAPPED)

    def test_outer_navigation_result_revokes_before_settling_or_suppression(self):
        from concurrent.futures import Future
        from types import SimpleNamespace
        from unittest.mock import Mock

        for status in (4, 5, 6):  # succeeded, canceled, aborted
            with self.subTest(status=status):
                node = self.node()
                node._lease_pub = Mock()
                node._lease_token = "a" * 32
                node._prepare_client = Mock()
                node._state = node.NAVIGATING
                node._latched_goal = SimpleNamespace(pose=SimpleNamespace(
                    position=SimpleNamespace(x=1.0, y=2.0)))
                revoke = Future()
                node._revoke_client.call_async.return_value = revoke

                node._publish_goal_keepalive()
                node._publish_goal_keepalive()  # No outer result during controller/recovery transitions.
                self.assertEqual(node._lease_pub.publish.call_count, 2)
                final = Future()
                final.set_result(SimpleNamespace(status=status, result=SimpleNamespace(error_code=0)))
                node._on_nav_result(final)
                self.assertEqual(node._state, node.REVOKING)
                node._revoke_client.call_async.assert_called_once()
                node._publish_goal_keepalive()
                self.assertEqual(node._lease_pub.publish.call_count, 2)
                node._evaluate()
                node._prepare_client.call_async.assert_not_called()
                self.assertEqual(node._suppressed, [])

                revoke.set_result(SimpleNamespace(success=True, message="DISARM acknowledged"))
                node._poll_motion_request()
                self.assertEqual(node._state, node.SETTLING)
                self.assertEqual(len(node._suppressed), int(status != 4))

    def test_unconfirmed_final_revocation_latches_physical_fault(self):
        from concurrent.futures import Future
        from types import SimpleNamespace
        from unittest.mock import Mock

        node = self.node()
        node._lease_pub = Mock()
        node._stop_client = Mock()
        node._state = node.NAVIGATING
        node._revoke_client.service_is_ready.return_value = False
        final = Future()
        final.set_result(SimpleNamespace(status=4, result=SimpleNamespace()))
        node._on_nav_result(final)
        self.assertEqual(node._state, node.PHYSICAL_FAULT)
        node._stop_client.call_async.assert_called_once()

    def test_simulation_path_does_not_request_physical_services(self):
        from unittest.mock import Mock
        node = self.node()
        node._request_motion = Mock()
        node._start_navigation = Mock()
        self.validated_path(node)
        node._start_navigation.assert_called_once()
        for _ in range(5):
            node._handle_no_usable_frontiers(0, 100)
        node._request_motion.assert_not_called()
