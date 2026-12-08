import ast
import math
from pathlib import Path
from types import SimpleNamespace
import unittest
from unittest.mock import Mock
from xml.etree import ElementTree

from lidar_robot.autonomous_lease import AutonomousLease
from lidar_robot.physical_retreat import PhysicalRetreat, RetreatLimits, RetreatStatus


ROS_SRC = Path(__file__).resolve().parents[2] / "ros2_ws/src"
BACKUP = ROS_SRC / "robot_base_bridge/robot_base_bridge/physical_backup_node.py"
BRINGUP = ROS_SRC / "robot_bringup/robot_bringup/physical.py"


def load_functions(path, names, namespace):
    functions = [node for node in ast.walk(ast.parse(path.read_text()))
                 if isinstance(node, ast.FunctionDef) and node.name in names]
    exec(compile(ast.Module(body=functions, type_ignores=[]), str(path), "exec"), namespace)
    return namespace


class PhysicalRetreatTests(unittest.TestCase):
    def test_signed_odometric_retreat(self):
        retreat = PhysicalRetreat(RetreatLimits(0.15, 0.025, 15), (0.0, 0.0, math.pi / 2), 0.0)
        self.assertEqual(retreat.step(1, (0.0, 0.02, math.pi / 2), authorized=True), -0.025)
        self.assertEqual(retreat.distance_m, 0.0)
        self.assertEqual(retreat.step(2, (0.0, -0.05, math.pi / 2), authorized=True), -0.025)
        self.assertAlmostEqual(retreat.distance_m, 0.05)
        self.assertEqual(retreat.step(3, (0.0, -0.15, math.pi / 2), authorized=True), 0.0)
        self.assertEqual(retreat.status, RetreatStatus.SUCCEEDED)

    def test_sideways_displacement_aborts_without_counting_as_retreat(self):
        retreat = PhysicalRetreat(RetreatLimits(0.15, 0.025, 15), (0, 0, 0), 0)
        self.assertEqual(retreat.step(1, (0, 0.18, 0), authorized=True), 0.0)
        self.assertEqual(retreat.distance_m, 0.0)
        self.assertEqual(retreat.status, RetreatStatus.EXCURSION)

    def test_goal_limits(self):
        for limits in [(0.21, 0.025, 15), (0.15, 0.15, 15), (0.15, 0.025, 16),
                       (math.nan, 0.025, 15), (0.15, 0, 15)]:
            with self.subTest(limits=limits), self.assertRaises(ValueError):
                RetreatLimits(*limits)

    def test_terminal_events_publish_zero(self):
        def make_node(now, lease_at, pose, cancel, time_limit):
            methods = load_functions(BACKUP, {"_tick", "_authorized", "_on_fault"}, {
                "time": SimpleNamespace(monotonic=lambda: now),
                "AutonomousLease": AutonomousLease, "RetreatStatus": RetreatStatus,
            })
            retreat = PhysicalRetreat(RetreatLimits(0.15, 0.025, time_limit), (0, 0, 0), 0)
            handle = SimpleNamespace(is_cancel_requested=cancel, publish_feedback=Mock())
            finished = Mock()
            finished.done.return_value = False
            node = SimpleNamespace(_selected=None, _geometry=None, _motion_sent=False, _started=0,
                                   _limits_for_goal=retreat.limits, _report=Mock(), _action=(handle, retreat, "lease", finished),
                                   _lease=("lease", lease_at), _base_status_at=now, _fault=False,
                                   BASE_STATUS_MAX_AGE_S=1.5, _pose=Mock(return_value=pose),
                                   _publish_velocity=Mock(), _result=Mock())
            node._authorized = lambda t, token: methods["_authorized"](node, t, token)
            node._tick = lambda: methods["_tick"](node)
            return node, retreat, finished, methods["_on_fault"]

        for now, lease_at, pose, cancel, time_limit, fault, expected in [
            (3, 3, (0, 0, 0), False, 15, False, RetreatStatus.NO_PROGRESS),
            (1, 1, None, False, 15, False, RetreatStatus.ODOM_UNAVAILABLE),
            (2, 2, (-0.02, 0, 0), False, 2, False, RetreatStatus.TIMEOUT),
            (1, 1, (-0.02, 0, 0), True, 15, False, RetreatStatus.CANCELED),
            (3, 1, (-0.02, 0, 0), False, 15, False, RetreatStatus.AUTHORIZATION_LOST),
            (1, 1, (-0.02, 0, 0), False, 15, True, RetreatStatus.AUTHORIZATION_LOST),
        ]:
            with self.subTest(status=expected, fault=fault):
                node, retreat, finished, on_fault = make_node(now, lease_at, pose, cancel, time_limit)
                if fault:
                    on_fault(node, None)
                else:
                    node._tick()
                node._publish_velocity.assert_called_once_with(0.0)
                self.assertEqual(retreat.status, expected)
                finished.set_result.assert_called_once()


class PhysicalRecoveryTreeTests(unittest.TestCase):
    def test_physical_recovery_allows_one_replan_after_motion_recovery(self):
        rewrite = load_functions(BRINGUP, {"rewrite_backup_tree"},
                                 {"ElementTree": ElementTree})["rewrite_backup_tree"]
        tree = ElementTree.fromstring(
            '<Tree><RecoveryNode name="NavigateRecovery" number_of_retries="6">'
            '<PipelineSequence name="NavigateWithReplanning">'
            '<RateController hz="1.0"><RecoveryNode name="ComputePathToPose">'
            '<ComputePathToPose/><Sequence/></RecoveryNode></RateController>'
            '<RecoveryNode name="FollowPath" number_of_retries="1">'
            '<FollowPath error_code_id="{follow_path_error_code}"/><Sequence/>'
            '</RecoveryNode></PipelineSequence>'
            '<RoundRobin name="RecoveryActions"><Sequence name="ClearingActions"/>'
            '<Spin spin_dist="1.57"/><Wait wait_duration="5"/>'
            '<BackUp backup_dist="0.30" backup_speed="0.15" error_code_id="{backup}"/>'
            '</RoundRobin></RecoveryNode></Tree>')
        gated = ElementTree.fromstring(ElementTree.tostring(tree))
        rewrite(tree)
        self.assertEqual(tree[0].get("number_of_retries"), "1")
        pipeline, recovery = tree[0]
        self.assertEqual([child.tag for child in pipeline], ["RateController", "FollowPath"])
        self.assertEqual(pipeline[0].get("hz"), "1.0")
        self.assertEqual(pipeline[1].get("error_code_id"), "{follow_path_error_code}")
        self.assertEqual([child.tag for child in recovery], ["BackUp", "Spin"])
        self.assertEqual(recovery[0].attrib, {
            "backup_dist": "0.15", "backup_speed": "0.025", "time_allowance": "15",
            "server_name": "physical_backup", "error_code_id": "{backup}",
        })
        self.assertEqual(recovery[1].attrib, {"spin_dist": "0.35", "time_allowance": "3.0"})
        rewrite(gated, geometry_aware=True)
        self.assertEqual(gated.find(".//RateController").attrib, {"hz": "2.0"})
        self.assertEqual(gated.find(".//RateController")[0].tag, "ComputePathToPose")
        attempt = gated.find(".//RoundRobin/Sequence")
        self.assertEqual([child.tag for child in attempt], ["Script", "BackUp"])
        self.assertEqual(attempt[1].get("error_code_id"), "{backup_code_id}")
        with self.assertRaises(RuntimeError):
            rewrite(ElementTree.fromstring("<RoundRobin/>"))

    def test_only_opted_in_physical_navigator_receives_tree_override(self):
        def node(**kwargs):
            return kwargs

        nav2_actions = load_functions(BRINGUP, {"nav2_actions"}, {"Node": node})["nav2_actions"]
        stock = {action["name"]: action for action in nav2_actions("params")}
        custom = {action["name"]: action for action in nav2_actions("params", tree_path="retreat.xml")}
        self.assertEqual(stock["bt_navigator"]["parameters"], ["params", {"use_sim_time": False}])
        self.assertEqual(custom["bt_navigator"]["parameters"][-1],
                         {"default_nav_to_pose_bt_xml": "retreat.xml"})
        self.assertEqual(custom["behavior_server"], stock["behavior_server"])
        self.assertEqual(custom["velocity_smoother"]["remappings"], [("cmd_vel", "cmd_vel_nav")])
        self.assertEqual(custom["collision_monitor"]["remappings"], [])


class PhysicalTurnTests(unittest.TestCase):
    def test_turn_requires_signed_motion_and_stops_on_cancel(self):
        from lidar_robot.physical_retreat import PhysicalTurn

        turn = PhysicalTurn(-0.35, (0.0, 0.0, 0.0), 0.0, 15.0)
        self.assertEqual(turn.step(0.5, (0, 0, 0.35), authorized=True), -0.4)
        self.assertEqual(turn.step(1.0, (0, 0, -0.20), authorized=True, canceled=True), 0.0)
        self.assertEqual(turn.status, RetreatStatus.CANCELED)

        turn = PhysicalTurn(0.35, (0.0, 0.0, 0.0), 0.0, 15.0)
        self.assertEqual(turn.step(1.0, (0, 0, 0.35), authorized=True), 0.0)
        self.assertEqual(turn.status, RetreatStatus.TURN_SUCCEEDED)

    def test_slow_zone_turn_can_finish_but_stationary_turn_aborts(self):
        from lidar_robot.physical_retreat import PhysicalTurn

        turn = PhysicalTurn(0.35, (0.0, 0.0, 0.0), 0.0, 15.0)
        for elapsed in range(1, 5):
            self.assertEqual(turn.step(elapsed, (0, 0, 0.08 * elapsed), authorized=True), 0.4)
        self.assertEqual(turn.step(4.5, (0, 0, 0.36), authorized=True), 0.0)
        self.assertEqual(turn.status, RetreatStatus.TURN_SUCCEEDED)

        stalled = PhysicalTurn(0.35, (0.0, 0.0, 0.0), 0.0, 15.0)
        self.assertEqual(stalled.step(3.0, (0, 0, 0), authorized=True), 0.0)
        self.assertEqual(stalled.status, RetreatStatus.TURN_NO_PROGRESS)
