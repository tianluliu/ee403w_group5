"""STATIC structure checks for the ROS 2 package skeletons.

These checks validate package metadata and preserve the project's safety boundaries.

The dynamic simulator is intentionally allowed to contain a simulated motor-command path,
but it must be hard-wired to the mock configuration and must use only in-memory simulated
motor-controller/transport objects. It must never be capable of reaching real motor hardware.
"""

import ast
import re
import sys
import unittest
import xml.etree.ElementTree as ET

from _bootstrap import REPO_ROOT

WS_SRC = REPO_ROOT / "ros2_ws" / "src"

PACKAGES = (
    "robot_base_bridge",
    "robot_mock",
    "robot_bringup",
    "robot_explorer",
)

ALLOWED_THIRD_PARTY = {
    "rclpy",
    "rcl_interfaces",
    "std_msgs",
    "std_srvs",
    "diagnostic_msgs",
    "nav2_common",
    "ament_index_python",
    "yaml",
    "sensor_msgs",
    "geometry_msgs",
    "nav_msgs",
    "nav2_msgs",
    "lifecycle_msgs",
    "action_msgs",
    "tf2_ros",
    "visualization_msgs",
    "launch",
    "launch_ros",
    "setuptools",
    "lidar_robot",
}

LOCAL = set(PACKAGES)


def py_files(pkg):
    return sorted(
        p
        for p in (WS_SRC / pkg).rglob("*.py")
        if "__pycache__" not in p.parts
    )


def code_tokens(path):
    """Identifiers, import module names and non-docstring string constants of a module."""
    tree = ast.parse(
        path.read_text(),
        filename=str(path),
        feature_version=(3, 12),
    )

    docstrings = set()

    for node in ast.walk(tree):
        if isinstance(
            node,
            (
                ast.Module,
                ast.ClassDef,
                ast.FunctionDef,
                ast.AsyncFunctionDef,
            ),
        ):
            body = node.body

            if (
                body
                and isinstance(body[0], ast.Expr)
                and isinstance(body[0].value, ast.Constant)
                and isinstance(body[0].value.value, str)
            ):
                docstrings.add(id(body[0].value))

    tokens = []

    for node in ast.walk(tree):
        if isinstance(node, ast.Name):
            tokens.append(node.id)

        elif isinstance(node, ast.Attribute):
            tokens.append(node.attr)

        elif isinstance(node, ast.alias):
            tokens.append(node.name)

        elif isinstance(node, ast.ImportFrom) and node.module:
            tokens.append(node.module)
            tokens.extend(
                f"{node.module}.{alias.name}"
                for alias in node.names
            )

        elif (
            isinstance(node, ast.Constant)
            and isinstance(node.value, str)
            and id(node) not in docstrings
        ):
            tokens.append(node.value)

    return tokens


class PackageMetadataTests(unittest.TestCase):
    def test_expected_team_packages_exist(self):
        # External dependencies such as sllidar_ros2 may also be imported into
        # ros2_ws/src by vcstool. Only the team's robot_* packages are checked here.
        found = sorted(
            p.name
            for p in WS_SRC.iterdir()
            if p.is_dir() and p.name.startswith("robot_")
        )

        self.assertEqual(found, sorted(PACKAGES))

    def test_package_xml_is_well_formed_and_consistent(self):
        for pkg in PACKAGES:
            with self.subTest(pkg=pkg):
                root = ET.parse(
                    WS_SRC / pkg / "package.xml"
                ).getroot()

                self.assertEqual(root.tag, "package")
                self.assertEqual(root.get("format"), "3")
                self.assertEqual(root.findtext("name"), pkg)

                export = root.find("export")
                self.assertIsNotNone(export)
                self.assertEqual(
                    export.findtext("build_type"),
                    "ament_python",
                )

                self.assertTrue(root.findtext("version"))

    def test_resource_marker_and_python_package_exist(self):
        for pkg in PACKAGES:
            with self.subTest(pkg=pkg):
                self.assertTrue(
                    (
                        WS_SRC
                        / pkg
                        / "resource"
                        / pkg
                    ).is_file()
                )

                self.assertTrue(
                    (
                        WS_SRC
                        / pkg
                        / pkg
                        / "__init__.py"
                    ).is_file()
                )

                self.assertTrue(
                    (
                        WS_SRC
                        / pkg
                        / "setup.py"
                    ).is_file()
                )

    def test_setup_py_name_matches_and_entry_points_resolve(self):
        expected = {
            "robot_base_bridge": {
                "physical_backup_node": ("robot_base_bridge.physical_backup_node", "main"),
                "physical_path_planner": ("robot_base_bridge.physical_path_planner", "main"),
                "manual_receiver": ("robot_base_bridge.manual_receiver", "main"),
                "physical_base_node": ("robot_base_bridge.physical_base_node", "main"),
                "physical_twist_governor": ("robot_base_bridge.physical_twist_governor", "main"),
                "heartbeat_node": (
                    "robot_base_bridge.heartbeat_node",
                    "main",
                ),
            },

            "robot_mock": {
                "mock_scan_node": (
                    "robot_mock.mock_scan_node",
                    "main",
                ),
                "mock_robot_node": (
                    "robot_mock.mock_robot_node",
                    "main",
                ),
            },

            "robot_bringup": {},

            "robot_explorer": {
                "physical_readiness_node": ("robot_explorer.physical_readiness", "main"),
                "explorer_node": (
                    "robot_explorer.explorer_node",
                    "main",
                ),
            },
        }

        for pkg in PACKAGES:
            with self.subTest(pkg=pkg):
                text = (
                    WS_SRC
                    / pkg
                    / "setup.py"
                ).read_text()

                self.assertIn(
                    f'package_name = "{pkg}"',
                    text,
                )

                entries = {
                    match[0]: (
                        match[1],
                        match[2],
                    )
                    for match in re.findall(
                        r'"(\w+) = ([\w.]+):(\w+)"',
                        text,
                    )
                }

                self.assertEqual(
                    entries,
                    expected[pkg],
                )

                for module, func in entries.values():
                    path = (
                        WS_SRC
                        / pkg
                        / (
                            module.replace(".", "/")
                            + ".py"
                        )
                    )

                    self.assertTrue(
                        path.is_file(),
                        path,
                    )

                    tree = ast.parse(
                        path.read_text()
                    )

                    names = {
                        node.name
                        for node in tree.body
                        if isinstance(
                            node,
                            ast.FunctionDef,
                        )
                    }

                    self.assertIn(
                        func,
                        names,
                    )

    def test_setup_cfg_installs_scripts_into_the_package_libdir(self):
        for pkg in (
            "robot_base_bridge",
            "robot_mock",
            "robot_explorer",
        ):
            text = (
                WS_SRC
                / pkg
                / "setup.cfg"
            ).read_text()

            self.assertIn(
                f"script_dir=$base/lib/{pkg}",
                text,
            )

            self.assertIn(
                f"install_scripts=$base/lib/{pkg}",
                text,
            )

    def test_launch_files_parse_and_define_generate_launch_description(self):
        launch_dir = (
            WS_SRC
            / "robot_bringup"
            / "launch"
        )

        files = sorted(
            launch_dir.glob("*.launch.py")
        )

        self.assertEqual(
            [f.name for f in files],
            [
                "heartbeat.launch.py",
                "mock.launch.py",
                "physical_explore.launch.py",
                "physical_hardware.launch.py",
                "physical_manual.launch.py",
                "physical_nav.launch.py",
                "physical_slam.launch.py",
                "sim.launch.py",
                "sim_nav.launch.py",
                "sim_slam.launch.py",
            ],
        )

        for launch_file in files:
            with self.subTest(
                file=launch_file.name
            ):
                tree = ast.parse(
                    launch_file.read_text(),
                    feature_version=(3, 12),
                )

                self.assertIn(
                    "generate_launch_description",
                    {
                        node.name
                        for node in tree.body
                        if isinstance(
                            node,
                            ast.FunctionDef,
                        )
                    },
                )

    def test_launch_files_installed_by_setup_py_use_the_launch_glob(self):
        text = (
            WS_SRC
            / "robot_bringup"
            / "setup.py"
        ).read_text()

        self.assertIn(
            'glob("launch/*.launch.py")',
            text,
        )


class SafetyBoundaryTests(unittest.TestCase):
    def test_every_import_is_stdlib_ros_or_ours(self):
        stdlib = set(
            sys.stdlib_module_names
        )

        for pkg in PACKAGES:
            for path in py_files(pkg):
                tree = ast.parse(
                    path.read_text(),
                    filename=str(path),
                    feature_version=(3, 12),
                )

                for node in ast.walk(tree):
                    mods = []

                    if isinstance(
                        node,
                        ast.Import,
                    ):
                        mods = [
                            alias.name.split(".")[0]
                            for alias in node.names
                        ]

                    elif (
                        isinstance(
                            node,
                            ast.ImportFrom,
                        )
                        and node.level == 0
                        and node.module
                    ):
                        mods = [
                            node.module.split(".")[0]
                        ]

                    for mod in mods:
                        with self.subTest(
                            file=path.name,
                            module=mod,
                        ):
                            self.assertTrue(
                                mod in stdlib
                                or mod in ALLOWED_THIRD_PARTY
                                or mod in LOCAL
                            )

    def test_motor_command_ownership_is_limited_to_the_base_nodes(self):
        # Simulation and physical base each have one motor owner. The
        # physical launch helper routes topics and configures the LiDAR.

        forbidden = (
            "cmd_vel",
            "Twist",
            "serial",
            "/dev/tty",
            "MotorBridge",
            "twist_to_drive",
            "lidar_robot.bridge",
            "lidar_robot.transport",
            "lidar_robot.kinematics",
            "lidar_robot.mock_mcu",
        )

        for pkg in PACKAGES:
            for path in py_files(pkg):
                relative = path.relative_to(WS_SRC).as_posix()
                if relative in {
                    "robot_mock/robot_mock/mock_robot_node.py",
                    "robot_base_bridge/robot_base_bridge/physical_base_node.py",
                }:
                    continue

                tokens = code_tokens(path)
                if relative == "robot_base_bridge/robot_base_bridge/manual_receiver.py":
                    publishers = [
                        ast.unparse(call) for call in ast.walk(ast.parse(path.read_text()))
                        if isinstance(call, ast.Call) and isinstance(call.func, ast.Attribute)
                        and call.func.attr == "create_publisher"
                    ]
                    self.assertEqual(publishers, ["self.create_publisher(TwistStamped, '/cmd_vel_nav', 1)"])
                    tokens = [token for token in tokens if token not in {
                        "/cmd_vel_nav", "/cmd_vel_smoothed_raw", "/cmd_vel_smoothed", "/cmd_vel",
                        "TwistStamped", "geometry_msgs.msg.TwistStamped",
                    }]

                if relative == "robot_bringup/launch/physical_manual.launch.py":
                    tokens = [token for token in tokens if token not in {
                        "cmd_vel", "cmd_vel_nav", "cmd_vel_smoothed", "cmd_vel_smoothed_raw",
                    }]

                if relative == "robot_base_bridge/robot_base_bridge/physical_backup_node.py":
                    publishers = [
                        ast.unparse(call) for call in ast.walk(ast.parse(path.read_text()))
                        if isinstance(call, ast.Call) and isinstance(call.func, ast.Attribute)
                        and call.func.attr == "create_publisher"
                    ]
                    self.assertEqual(publishers, ["self.create_publisher(TwistStamped, 'cmd_vel_nav', 1)",
                                                  "self.create_publisher(String, '/physical/recovery', 10)"])
                    tokens = [token for token in tokens if token not in {
                        "cmd_vel_nav", "TwistStamped", "geometry_msgs.msg.TwistStamped",
                        "Physical BackUp started through cmd_vel_nav",
                    }]

                if relative == "robot_base_bridge/robot_base_bridge/physical_twist_governor.py":
                    publishers = [
                        ast.unparse(call) for call in ast.walk(ast.parse(path.read_text()))
                        if isinstance(call, ast.Call) and isinstance(call.func, ast.Attribute)
                        and call.func.attr == "create_publisher"
                    ]
                    self.assertCountEqual(publishers, ["self.create_publisher(TwistStamped, 'cmd_vel_smoothed', 1)",
                                                       "self.create_publisher(String, '/physical/curve_guard', 10)"])
                    tokens = [token for token in tokens if token not in {
                        "cmd_vel_smoothed", "cmd_vel_smoothed_raw", "Twist", "TwistStamped",
                        "geometry_msgs.msg.TwistStamped", "lidar_robot.wheel_feedback.Twist",
                    }]

                if relative == "robot_base_bridge/robot_base_bridge/physical_path_planner.py":
                    publishers = [
                        ast.unparse(call) for call in ast.walk(ast.parse(path.read_text()))
                        if isinstance(call, ast.Call) and isinstance(call.func, ast.Attribute)
                        and call.func.attr == "create_publisher"
                    ]
                    self.assertCountEqual(publishers, ["self.create_publisher(Path, '/plan', 1)",
                                                       "self.create_publisher(String, '/physical/path_feasibility', 10)",
                                                       "self.create_publisher(Bool, '/physical/planner_ready', "
                                                       "QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))"])
                    tokens = [token for token in tokens if token not in {
                        "/cmd_vel_smoothed", "TwistStamped", "geometry_msgs.msg.TwistStamped",
                    }]

                if path.read_text().strip():
                    self.assertTrue(
                        tokens,
                        f"no tokens extracted from {path.name}",
                    )

                for word in forbidden:
                    if relative == "robot_bringup/robot_bringup/physical.py" and word in {"serial", "cmd_vel"}:
                        continue
                    with self.subTest(
                        file=path.name,
                        word=word,
                    ):
                        self.assertFalse(
                            [
                                token
                                for token in tokens
                                if word in token
                            ],
                            tokens,
                        )

    def test_dynamic_simulator_cannot_reach_real_motor_hardware(self):
        path = (
            WS_SRC
            / "robot_mock"
            / "robot_mock"
            / "mock_robot_node.py"
        )

        text = path.read_text()

        # The simulator must reject the real hardware configuration before
        # constructing any simulated drivetrain/control objects.
        self.assertIn(
            "if not cfg.is_mock:",
            text,
        )

        self.assertLess(
            text.index("if not cfg.is_mock:"),
            text.index("Simulator2D("),
        )

        # The simulated Elegoo Uno R3 path must remain entirely in memory.
        self.assertIn(
            "MockMotorController",
            text,
        )

        self.assertIn(
            "LoopbackTransport",
            text,
        )

        self.assertNotIn(
            "/dev/ttyACM",
            text,
        )

        self.assertNotIn(
            "/dev/ttyUSB",
            text,
        )

        self.assertNotIn(
            "SerialTransport",
            text,
        )

    def test_mock_launch_is_hard_wired_to_the_mock_config(self):
        text = (
            WS_SRC
            / "robot_bringup"
            / "launch"
            / "mock.launch.py"
        ).read_text()

        self.assertIn(
            '"robot.mock.toml"',
            text,
        )

        self.assertNotIn(
            '"robot.toml"',
            text,
        )

        self.assertNotIn(
            "DeclareLaunchArgument",
            text,
        )

        self.assertIn(
            "mock_tf_edges",
            text,
        )

    def test_sim_launch_is_hard_wired_to_mock_config(self):
        text = (
            WS_SRC
            / "robot_bringup"
            / "launch"
            / "sim.launch.py"
        ).read_text()

        self.assertIn(
            '"robot.mock.toml"',
            text,
        )

        self.assertNotIn(
            '"robot.toml"',
            text,
        )

        self.assertNotIn(
            "DeclareLaunchArgument",
            text,
        )

    def test_mock_scan_node_refuses_non_mock_configs(self):
        text = (
            WS_SRC
            / "robot_mock"
            / "robot_mock"
            / "mock_scan_node.py"
        ).read_text()

        self.assertIn(
            "if not cfg.is_mock:",
            text,
        )

        self.assertLess(
            text.index("if not cfg.is_mock:"),
            text.index("MockLidar(cfg.lidar"),
        )

    def test_dynamic_simulator_refuses_non_mock_configs(self):
        text = (
            WS_SRC
            / "robot_mock"
            / "robot_mock"
            / "mock_robot_node.py"
        ).read_text()

        self.assertIn(
            "if not cfg.is_mock:",
            text,
        )

        self.assertLess(
            text.index("if not cfg.is_mock:"),
            text.index("Simulator2D("),
        )

    def test_the_code_token_extractor_actually_sees_code_and_skips_docstrings(self):
        sample = (
            WS_SRC
            / "robot_base_bridge"
            / "robot_base_bridge"
            / "heartbeat_node.py"
        )

        tokens = code_tokens(sample)

        self.assertIn(
            "rclpy",
            tokens,
        )

        self.assertIn(
            "/robot/heartbeat",
            tokens,
        )

        self.assertFalse(
            [
                token
                for token in tokens
                if "no serial port" in token
            ]
        )


class PhysicalExploreLaunchTests(unittest.TestCase):
    def launch(self, args, config):
        import json
        import math
        from dataclasses import astuple
        from types import SimpleNamespace
        from unittest.mock import Mock

        from lidar_robot.recovery_geometry import AxleEnvelope

        filename = WS_SRC / "robot_bringup/launch/physical_explore.launch.py"
        tree = ast.parse(filename.read_text())
        tree.body = [node for node in tree.body if isinstance(node, ast.FunctionDef)]
        namespace = {
            "json": json, "math": math, "astuple": astuple, "AxleEnvelope": AxleEnvelope,
            "ValidatedGeometry": Mock(),
            "FEEDBACK_PROFILE": "wheel-feedback-v5",
            "os": SimpleNamespace(environ={}),
            "LaunchConfiguration": lambda name: SimpleNamespace(perform=lambda _: args.get(name, "0.5")),
            "physical_config": Mock(side_effect=lambda _, motion: (
                self.validate_motion(config, motion), config)),
            "include": Mock(),
            "Node": Mock(),
            "RegisterEventHandler": Mock(),
            "OnProcessExit": Mock(),
            "EmitEvent": Mock(),
            "Shutdown": Mock(),
        }
        physical = WS_SRC / "robot_bringup/robot_bringup/physical.py"
        geometry = next(n for n in ast.parse(physical.read_text()).body
                        if isinstance(n, ast.FunctionDef) and n.name == "navigation_geometry")
        tree.body.insert(0, geometry)
        exec(compile(tree, str(filename), "exec"), namespace)
        return namespace

    @staticmethod
    def validate_motion(config, motion):
        if motion and not config.safety.motors_enabled:
            raise ValueError("enable_motion requires safety.motors_enabled")
        return "robot.toml"

    def test_calibration_keeps_costmap_and_isolates_navigation_velocity(self):
        from unittest.mock import Mock

        path = WS_SRC / "robot_bringup/robot_bringup/physical.py"
        definition = next(n for n in ast.parse(path.read_text()).body
                          if isinstance(n, ast.FunctionDef) and n.name == "nav2_actions")
        env = {"Node": Mock(side_effect=lambda **kwargs: kwargs)}
        exec(compile(ast.Module(body=[definition], type_ignores=[]), str(path), "exec"), env)
        actions = env["nav2_actions"]("physical.yaml", calibration=True)
        self.assertEqual([entry["name"] for entry in actions[:-1]],
                         ["controller_server", "velocity_smoother", "collision_monitor"])
        self.assertEqual(actions[0]["remappings"], [("cmd_vel", "calibration_unused_cmd_vel")])
        self.assertEqual(actions[1]["remappings"], [("cmd_vel", "cmd_vel_nav")])
        self.assertEqual(actions[2]["remappings"], [])
        self.assertEqual(actions[-1]["parameters"][0]["node_names"],
                         ["controller_server", "velocity_smoother", "collision_monitor"])
        governed = env["nav2_actions"]("physical.yaml", calibration=True, govern_curvature=True)
        self.assertEqual(governed[1]["remappings"], [("cmd_vel", "cmd_vel_nav"),
                                                   ("cmd_vel_smoothed", "cmd_vel_smoothed_raw")])
        self.assertEqual(governed[2]["remappings"], [])
        directional = env["nav2_actions"]("physical.yaml", directional_planner=True, tree_path="tree.xml")
        self.assertEqual(directional[-1]["parameters"][0]["node_names"],
                         ["controller_server", "planner_server", "bt_navigator",
                          "velocity_smoother", "collision_monitor"])


    def test_preview_keeps_motors_off_and_omits_physical_services(self):
        from lidar_robot.config import load_config

        config = load_config(REPO_ROOT / "config/robot.toml")
        env = self.launch(dict(enable_motion="false", autonomous="false", manual_slam_validated="false", navigation_autostart="true"),
                          config)
        env["_exploration_actions"](None)
        env["include"].assert_called_once_with("robot_bringup", "physical_nav.launch.py",
                                               config_path="robot.toml", enable_motion="false",
                                               manual_slam_validated="false", navigation_autostart="true",
                                               physical_backup="false")
        params = env["Node"].call_args.kwargs["parameters"][0]
        self.assertFalse(params["autonomous"])
        self.assertEqual(params["axle_frontier_geometry"], "[-0.06, 0.26, -0.19, 0.19, 0.02]")
        self.assertNotIn("prepare_motion_service", params)
        self.assertNotIn("stop_motion_service", params)
        self.assertNotIn("physical_nav_manager", params)
        self.assertNotIn("decision_period_s", params)

    def test_powered_exploration_requires_all_opt_ins_and_routes_through_nav(self):
        from dataclasses import replace
        from lidar_robot.config import load_config
        from lidar_robot.recovery_geometry import AxleEnvelope

        config = load_config(REPO_ROOT / "config/robot.toml")
        enabled = replace(config, safety=replace(config.safety, motors_enabled=True))
        args = dict(enable_motion="true", autonomous="true", manual_slam_validated="true")
        for key in args:
            with self.subTest(key=key):
                env = self.launch({**args, key: "false"}, enabled)
                with self.assertRaisesRegex(ValueError, "powered exploration requires"):
                    env["_exploration_actions"](None)
                env["Node"].assert_not_called()
        env = self.launch(args, config)
        with self.assertRaisesRegex(ValueError, "motors_enabled"):
            env["_exploration_actions"](None)

        env = self.launch(args, enabled)
        with self.assertRaisesRegex(ValueError, "requires EE403W_VALIDATED_GEOMETRY_FILE"):
            env["_exploration_actions"](None)
        env["os"].environ["EE403W_VALIDATED_GEOMETRY_FILE"] = "measured.json"
        envelope = AxleEnvelope(-0.06, 0.26, -0.19, 0.19, 0.02)
        env["ValidatedGeometry"].load.return_value.envelope = envelope
        env["ValidatedGeometry"].load.return_value.drive_control = "open-loop"
        env["_exploration_actions"](None)
        env["include"].assert_called_once_with("robot_bringup", "physical_nav.launch.py",
                                               config_path="robot.toml", enable_motion="true",
                                               manual_slam_validated="true", navigation_autostart="false",
                                               physical_backup="true")
        params = env["Node"].call_args_list[0].kwargs["parameters"][0]
        self.assertTrue(params["autonomous"])
        self.assertEqual([params[name] for name in ("decision_period_s", "persistence_checks",
                                                   "settle_time_s", "failure_suppression_s")],
                         [0.5, 2, 0.5, 9.0])
        self.assertEqual(params["prepare_motion_service"], "/physical_base/prepare_autonomous_motion")
        self.assertEqual(params["stop_motion_service"], "/physical_base/stop")
        self.assertEqual(params["readiness_topic"], "/physical/timing")
        self.assertEqual(params["revoke_motion_service"], "/physical_base/revoke_autonomous_motion")
        self.assertEqual(env["Node"].call_args.kwargs["executable"], "physical_readiness_node")
        self.assertAlmostEqual(params["clearance_m"], envelope.clearance_radius)
        self.assertEqual(params["axle_frontier_geometry"], "[-0.06, 0.26, -0.19, 0.19, 0.02]")
        self.assertEqual(env["OnProcessExit"].call_count, 2)

        env["os"].environ["EE403W_WHEEL_FEEDBACK"] = "1"
        with self.assertRaisesRegex(ValueError, "stopping bounds for wheel-feedback-v5"):
            env["_exploration_actions"](None)
        env["ValidatedGeometry"].load.return_value.drive_control = env["FEEDBACK_PROFILE"]
        env["ValidatedGeometry"].load.return_value.forward_stop_m = 0.10
        env["Node"].reset_mock()
        env["_exploration_actions"](None)
        params = env["Node"].call_args_list[0].kwargs["parameters"][0]
        self.assertAlmostEqual(params["standoff_m"], 0.43)


if __name__ == "__main__":
    unittest.main()
