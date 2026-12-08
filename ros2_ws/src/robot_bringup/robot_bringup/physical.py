"""Shared launch building blocks for the physical graph."""

import json
import os
from tempfile import TemporaryDirectory
from xml.etree import ElementTree
from pathlib import Path

from launch.actions import DeclareLaunchArgument, EmitEvent, IncludeLaunchDescription, OpaqueFunction, RegisterEventHandler
from launch.event_handlers import OnProcessExit, OnShutdown
from launch.events import Shutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare

from lidar_robot.config import IncompleteHardwareConfig, load_config
from lidar_robot.validated_geometry import ValidatedGeometry
from lidar_robot.wheel_feedback import FEEDBACK_PROFILE


def root_path():
    root = os.environ.get("LIDAR_ROBOT_ROOT")
    if not root:
        raise RuntimeError("Set LIDAR_ROBOT_ROOT to the repository root.")
    return Path(root)


def config_argument():
    return DeclareLaunchArgument("config_path", default_value=str(root_path() / "config/robot.toml"))


def motion_argument():
    return DeclareLaunchArgument("enable_motion", default_value="false", choices=["false", "true"])


def include(package, filename, **arguments):
    return IncludeLaunchDescription(
        PythonLaunchDescriptionSource(PathJoinSubstitution([
            FindPackageShare(package), "launch", filename,
        ])),
        launch_arguments=arguments.items(),
    )


def physical_config(context, *, probe=False, motion=False):
    path = LaunchConfiguration("config_path").perform(context)
    cfg = load_config(path)
    cfg.require_complete("firmware")
    if cfg.encoders.present != "yes":
        raise ValueError("physical bringup requires encoders.present = 'yes'")
    if Path(cfg.serial.arduino_port).resolve() == Path(cfg.serial.lidar_port).resolve():
        raise ValueError("select different serial devices for the Uno and the RPLIDAR")
    if cfg.lidar.frame_id != "laser":
        raise ValueError("physical SLAM uses lidar.frame_id = 'laser'")
    if not probe:
        missing = cfg.missing("physical_odometry") + cfg.missing("physical_lidar")
        if missing:
            raise IncompleteHardwareConfig("physical_hardware", missing)
    if motion:
        if probe or not cfg.safety.motors_enabled:
            raise ValueError("enable_motion requires calibrated hardware and safety.motors_enabled")
        cfg.require_complete("physical_drive")
    return path, cfg


def hardware_actions(context):
    probe = LaunchConfiguration("probe_only").perform(context) == "true"
    motion = LaunchConfiguration("enable_motion").perform(context) == "true"
    path, cfg = physical_config(context, probe=probe, motion=motion)
    base = Node(
        package="robot_base_bridge", executable="physical_base_node", output="screen",
        parameters=[{
            "config_path": path, "enable_motion": motion, "raw_encoders_only": probe, "use_sim_time": False,
        }],
    )
    lidar = include(
        "sllidar_ros2", "sllidar_c1_launch.py",
        serial_port=cfg.serial.lidar_port, serial_baudrate=str(cfg.serial.lidar_baud),
        frame_id=cfg.lidar.frame_id, scan_mode="Standard",
    )
    actions = [
        RegisterEventHandler(OnProcessExit(target_action=base, on_exit=[
            EmitEvent(event=Shutdown(reason="physical base process exited")),
        ])),
        base, lidar,
    ]
    if not probe:
        mount = cfg.lidar
        actions.append(Node(
            package="tf2_ros", executable="static_transform_publisher", name="physical_laser_mount",
            arguments=[
                "--x", str(mount.mount_x_m), "--y", str(mount.mount_y_m),
                "--z", str(mount.mount_z_m), "--yaw", str(mount.mount_yaw_rad),
                "--pitch", "0", "--roll", "0", "--frame-id", "base_link", "--child-frame-id", "laser",
            ],
        ))
    return actions


def navigation_geometry(cfg, *, use_profile, require_profile=False):
    path = os.environ.get("EE403W_VALIDATED_GEOMETRY_FILE", "") if use_profile else ""
    if not path:
        if require_profile:
            raise ValueError("powered exploration requires EE403W_VALIDATED_GEOMETRY_FILE")
        return "", None

    profile = ValidatedGeometry.load(path)
    if require_profile:
        drive_control = FEEDBACK_PROFILE if os.environ.get("EE403W_WHEEL_FEEDBACK") == "1" else "open-loop"
        if profile.drive_control != drive_control:
            raise ValueError(f"Powered navigation requires measured stopping bounds for {drive_control}")
    envelope = profile.envelope
    xs, ys = zip(*cfg.body.footprint)
    if (envelope.front < max(xs) or envelope.rear > min(xs)
            or envelope.left < max(ys) or envelope.right > min(ys)
            or envelope.margin < cfg.body.footprint_padding_m):
        raise ValueError("Approved profile must cover the configured padded body")
    half_track = cfg.drivetrain.track_width_m / 2
    if not profile.envelope.right < -half_track < half_track < profile.envelope.left:
        raise ValueError("Measured envelope must extend outside both driven wheel centres")
    return path, profile


def navigation_actions(context):
    motion = LaunchConfiguration("enable_motion").perform(context) == "true"
    if motion and LaunchConfiguration("manual_slam_validated").perform(context) != "true":
        raise ValueError("validate controlled movement and manual SLAM before enabling Nav2 motion")
    backup = LaunchConfiguration("physical_backup").perform(context) == "true"
    calibration = LaunchConfiguration("calibration_only").perform(context) == "true"
    if calibration and (not motion or backup):
        raise ValueError("calibration_only requires supervised motion without recovery servers")
    if backup and not motion:
        raise ValueError("physical_backup requires the powered physical launch")
    path, cfg = physical_config(context, motion=motion)
    cfg.require_complete("physical_navigation")
    feedback = os.environ.get("EE403W_WHEEL_FEEDBACK") == "1"
    feedback_backup = backup and feedback
    profile_path, profile = navigation_geometry(cfg, use_profile=backup or not motion,
                                               require_profile=feedback_backup)
    # RewrittenYaml applies each leaf to both physical costmaps. Footprint needs
    # to remain a ROS string containing the polygon serialization.
    from nav2_common.launch import RewrittenYaml
    source_file = root_path() / "config/nav2_physical.yaml"
    rewrites = {
        "footprint": json.dumps(profile.footprint if profile else cfg.body.footprint),
        "footprint_padding": str(profile.envelope.margin if profile else cfg.body.footprint_padding_m),
    }
    stop_polygons, turn_slow, planner_bounds = {}, {}, {}
    if profile:
        import yaml
        config = yaml.safe_load(source_file.read_text())
        stop = config["collision_monitor"]["ros__parameters"]["VelocityPolygonHardStop"]
        stop_polygons = profile.hard_stop_polygons(stop)
        if feedback:
            slow = config["collision_monitor"]["ros__parameters"]["VelocityPolygonSlow"]
            for direction in ("forward", "rotate_left", "rotate_right"):
                xs, ys = zip(*json.loads(slow[direction]["points"]))
                hs_x, hs_y = zip(*json.loads(stop_polygons[direction]))
                planner_bounds[f"hold_{direction}"] = json.dumps([
                    min(*xs, *hs_x), max(*xs, *hs_x), min(*ys, *hs_y), max(*ys, *hs_y), 0.0,
                ])
            for kind in ("left", "right"):
                xs, ys = zip(*json.loads(slow[f"rotate_{kind}"]["points"]))
                turn_slow[kind] = json.dumps([min(xs), max(xs), min(ys), max(ys), 0.0])
        for direction, points in stop_polygons.items():
            rewrites[f"collision_monitor.ros__parameters.VelocityPolygonHardStop.{direction}.points"] = points
        rewrites.update({
            "global_costmap.global_costmap.ros__parameters.update_frequency": "2.0",
            "planner_server.ros__parameters.GridBased.allow_unknown": "false",
            "planner_server.ros__parameters.GridBased.tolerance": "0.08",
        })
    if feedback_backup:
        # For the 0.20 m minimum carrot, a 0.18 rad heading error implies
        # about 1.8/m curvature, with both wheels above their calibrated
        # sustaining targets at the 0.035 m/s minimum approach speed.
        rewrites["controller_server.ros__parameters.FollowPath.rotate_to_heading_min_angle"] = "0.18"
    parameters = RewrittenYaml(
        source_file=str(source_file),
        param_rewrites=rewrites,
        convert_types=True,
    )
    autostart = LaunchConfiguration("navigation_autostart").perform(context) == "true"
    actions = [include("robot_bringup", "physical_slam.launch.py",
                       config_path=path, enable_motion=LaunchConfiguration("enable_motion"))]
    tree_path = None
    if backup:
        tree_path, backup_actions = physical_backup_actions(
            profile_path, stop_polygons=stop_polygons, turn_slow=turn_slow, low_resource=feedback_backup)
        actions.extend(backup_actions)
    if feedback_backup and not calibration:
        slam_config = yaml.safe_load((root_path() / "config/slam_toolbox_physical.yaml").read_text())
        resolution = slam_config["slam_toolbox"]["ros__parameters"]["resolution"]
        planner = Node(package="robot_base_bridge", executable="physical_path_planner",
                       output="screen", parameters=[{"geometry_profile": str(Path(profile_path).resolve()),
                                                      "map_resolution_m": resolution, **planner_bounds}])
        actions.extend([
            RegisterEventHandler(OnProcessExit(target_action=planner, on_exit=[
                EmitEvent(event=Shutdown(reason="physical path planner exited")),
            ])),
            planner,
        ])
    if feedback:
        governor = Node(package="robot_base_bridge", executable="physical_twist_governor",
                        parameters=[{"track_width_m": cfg.drivetrain.track_width_m,
                                     "geometry_profile": str(Path(profile_path).resolve()) if profile else ""}])
        actions.extend([
            RegisterEventHandler(OnProcessExit(target_action=governor, on_exit=[
                EmitEvent(event=Shutdown(reason="physical twist governor exited")),
            ])),
            governor,
        ])
    return actions + nav2_actions(parameters, autostart=autostart, tree_path=tree_path,
                                  geometry_aware=bool(profile), calibration=calibration,
                                  govern_curvature=feedback, directional_planner=feedback_backup and not calibration)


def rewrite_backup_tree(tree, *, geometry_aware=False, low_resource=False):
    recovery = tree.find(".//RoundRobin[@name='RecoveryActions']")
    pipeline = tree.find(".//PipelineSequence[@name='NavigateWithReplanning']")
    follow = None if pipeline is None else pipeline.find("RecoveryNode[@name='FollowPath']")
    outer = tree.find(".//RecoveryNode[@name='NavigateRecovery']")
    expected = ["Sequence", "Spin", "Wait", "BackUp"]
    if (outer is None or recovery is None or [child.tag for child in recovery] != expected
            or follow is None or follow.find("FollowPath") is None):
        raise RuntimeError("Unexpected recovery layout in the installed Jazzy NavigateToPose tree")

    _, spin, _, backup = recovery
    backup.attrib.update(
        server_name="physical_backup", backup_dist="0.15", backup_speed="0.025", time_allowance="15")
    spin.attrib.update(spin_dist="0.35", time_allowance="3.0")
    # Allow a second plan only when a motion recovery actually succeeds.
    # A failed BackUp may proceed to one Spin within the same recovery tick.
    outer.set("number_of_retries", "1")
    recovery[:] = [backup] if geometry_aware else [backup, spin]
    # Escalate the first recoverable FollowPath failure directly to system recovery.
    pipeline[list(pipeline).index(follow)] = follow.find("FollowPath")
    if geometry_aware:
        # Jazzy reports the lowest nonzero blackboard code. Clear the
        # triggering codes only after the recovery condition has passed so
        # the BackUp result reaches the outer action if recovery fails.
        attempt = ElementTree.Element("Sequence", name="GeometryRecovery")
        attempt.append(ElementTree.Element(
            "Script", code="compute_path_error_code := 0; follow_path_error_code := 0"))
        backup.set("error_code_id", "{backup_code_id}")
        attempt.append(backup)
        recovery[:] = [attempt]
        # Preserve the live obstacle layer. A failed plan can trigger the
        # bounded recovery without first clearing its obstacle evidence.
        rate = pipeline.find("RateController")
        plan = None if rate is None else rate.find("RecoveryNode/ComputePathToPose")
        if plan is None:
            raise RuntimeError("Unexpected planner layout in the installed Jazzy NavigateToPose tree")
        rate[:] = [plan]
        rate.set("hz", "2.0")
        if low_resource:
            # Check validity twice per second and replan on invalidation,
            # goal change or recovery. Periodically replacing a valid path
            # can cancel an in-progress turn on a new whole-spin check.
            behavior = tree.find(".//BehaviorTree")
            wrapper = ElementTree.Element("Sequence")
            ElementTree.SubElement(wrapper, "Script", code="physical_path_current := false")
            behavior.remove(outer)
            wrapper.append(outer)
            behavior.append(wrapper)
            check = ElementTree.Element("Fallback")
            reuse = ElementTree.SubElement(check, "ReactiveSequence")
            ElementTree.SubElement(reuse, "ScriptCondition", code="physical_path_current")
            goal_updated = ElementTree.SubElement(reuse, "Inverter")
            ElementTree.SubElement(goal_updated, "GlobalUpdatedGoal")
            ElementTree.SubElement(reuse, "IsPathValid", path="{path}")
            compute = ElementTree.SubElement(check, "Sequence")
            compute.append(plan)
            ElementTree.SubElement(compute, "Script", code="physical_path_current := true")
            rate[:] = [check]
            attempt[0].set("code", attempt[0].get("code") + "; physical_path_current := false")


def physical_backup_actions(profile_path="", *, stop_polygons=None, turn_slow=None, low_resource=False):
    from ament_index_python.packages import get_package_share_directory
    source = (Path(get_package_share_directory("nav2_bt_navigator")) / "behavior_trees"
              / "navigate_to_pose_w_replanning_and_recovery.xml")
    tree = ElementTree.parse(source)
    rewrite_backup_tree(tree, geometry_aware=bool(profile_path), low_resource=low_resource)
    scratch = TemporaryDirectory(prefix="rover-physical-nav-")
    output = Path(scratch.name) / "navigate_to_pose.xml"
    tree.write(output, encoding="utf-8", xml_declaration=True)

    def cleanup(_context):
        scratch.cleanup()

    parameters = {"use_sim_time": False}
    if profile_path:
        parameters["geometry_profile"] = str(Path(profile_path).resolve())
        for direction, points in stop_polygons.items():
            parameters[f"hard_stop_{direction}"] = points
        for kind, bounds in (turn_slow or {}).items():
            parameters[f"slow_rotate_{kind}"] = bounds
    backup = Node(package="robot_base_bridge", executable="physical_backup_node",
                  output="screen", parameters=[parameters])
    return str(output), [
        RegisterEventHandler(OnShutdown(on_shutdown=[OpaqueFunction(function=cleanup)])),
        RegisterEventHandler(OnProcessExit(target_action=backup, on_exit=[
            EmitEvent(event=Shutdown(reason="physical backup process exited")),
        ])),
        backup,
    ]


def nav2_actions(parameters, *, autostart=True, tree_path=None, geometry_aware=False,
                 calibration=False, govern_curvature=False, directional_planner=False):
    # Only launch the navigation servers that have a defined route through
    # velocity smoothing and collision monitoring. There are no docking clients.
    nav_output = "calibration_unused_cmd_vel" if calibration else "cmd_vel_nav"
    smoother_remaps = [("cmd_vel", "cmd_vel_nav")]
    if govern_curvature:
        smoother_remaps.append(("cmd_vel_smoothed", "cmd_vel_smoothed_raw"))
    servers = (
        ("nav2_controller", "controller_server", [("cmd_vel", nav_output)]),
        ("nav2_smoother", "smoother_server", []),
        ("nav2_planner", "planner_server",
         [("compute_path_to_pose", "compute_path_to_pose_geometric"), ("plan", "plan_geometric")]
         if directional_planner else []),
        ("nav2_behaviors", "behavior_server", [("cmd_vel", nav_output)]),
        ("nav2_bt_navigator", "bt_navigator", []),
        ("nav2_velocity_smoother", "velocity_smoother", smoother_remaps),
        ("nav2_collision_monitor", "collision_monitor", []),
    )
    if directional_planner:
        # Both path smoothing and generic motion behaviors are unused by
        # the geometry-aware tree. Keep planner_server for its costmap
        # and IsPathValid service and velocity_smoother for commands.
        servers = tuple(server for server in servers if server[1] not in {"smoother_server", "behavior_server"})
    if calibration:
        # Keep the local costmap publishing the FootprintApproach polygon.
        # Omit goal dispatch, planning and recovery during supervised pulses.
        needed = {"controller_server", "velocity_smoother", "collision_monitor"}
        servers = tuple(server for server in servers if server[1] in needed)
    navigator = {"default_nav_to_pose_bt_xml": tree_path}
    if directional_planner:
        navigator.update(navigators=["navigate_to_pose"], wait_for_service_timeout=4000)
    if geometry_aware:
        navigator["error_code_names"] = ["compute_path_error_code", "follow_path_error_code", "backup_code_id"]
    return [
        *[Node(package=package, executable=name, name=name, output="screen",
               parameters=[parameters, {"use_sim_time": False}]
               + ([navigator]
                  if name == "bt_navigator" and tree_path is not None else []),
               remappings=remappings)
          for package, name, remappings in servers],
        Node(package="nav2_lifecycle_manager", executable="lifecycle_manager",
             name="lifecycle_manager_physical_navigation", output="screen",
             parameters=[{"autostart": autostart, "node_names": [name for _, name, _ in servers]}]),
    ]
