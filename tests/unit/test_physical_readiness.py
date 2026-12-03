"""Host checks of the physical-only readiness gate without importing ROS."""

import ast
from concurrent.futures import Future
from types import SimpleNamespace
import unittest
from unittest.mock import Mock

from _bootstrap import REPO_ROOT


class PhysicalReadinessTests(unittest.TestCase):
    def setUp(self):
        path = REPO_ROOT / "ros2_ws/src/robot_explorer/robot_explorer/physical_readiness.py"
        source = ast.parse(path.read_text())
        source.body = [node for node in source.body if not isinstance(node, (ast.Import, ast.ImportFrom))]
        request = Mock()
        request.STARTUP = 0
        self.env = {"Node": object, "ManageLifecycleNodes": SimpleNamespace(Request=request)}
        exec(compile(source, str(path), "exec"), self.env)
        self.ages = {"scan": (0.4, 0.05), "odom": (0.02, 0.02)}
        self.edges = {"odom->base_link": 0.02, "map->odom": 0.2, "base_link->laser": 0,
                      "map->base_link": 0.2}
        self.blockers = self.env["localization_blockers"]

    def test_accepts_delayed_scan_with_matching_history_and_full_graph(self):
        self.assertEqual(self.blockers(self.ages, self.edges, True, True), [])

    def test_refuses_missing_map_chain_or_scan_time_history(self):
        self.edges.pop("map->base_link")
        self.assertEqual(self.blockers(self.ages, self.edges, False, False),
                         ["map->base_link", "odom->laser at scan stamp", "/map from SLAM"])

    def test_refuses_stale_odom_even_if_tf_lookup_still_resolves(self):
        self.ages["odom"] = (1.3, 1.3)
        self.edges["odom->base_link"] = 1.3
        self.assertEqual(self.blockers(self.ages, self.edges, True, True),
                         ["/odom fresh", "odom->base_link"])

    def test_lifecycle_startup_waits_for_localization_and_reports_active(self):
        readiness = self.env["PhysicalReadiness"]
        gate = readiness.__new__(readiness)
        gate.get_logger = Mock()
        gate._startup = Mock()
        gate._startup.call_async.return_value = Future()
        gate._status = Mock()
        gate._status.call_async.return_value = Future()
        gate._start_request = gate._status_request = None
        gate._startup_ok = False
        gate._active_until = 0.0
        self.env["Trigger"] = SimpleNamespace(Request=Mock())
        self.assertFalse(gate._update_lifecycle(False, 1.0))
        gate._startup.call_async.assert_not_called()
        self.assertFalse(gate._update_lifecycle(True, 2.0))
        gate._start_request.set_result(SimpleNamespace(success=True))
        self.assertFalse(gate._update_lifecycle(True, 3.0))
        gate._status_request[0].set_result(SimpleNamespace(success=True))
        self.assertTrue(gate._update_lifecycle(True, 4.0))
        gate._startup.call_async.assert_called_once()
