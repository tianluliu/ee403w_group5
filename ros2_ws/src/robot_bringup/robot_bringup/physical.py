"""Shared launch building blocks for the physical graph."""

import json
import os
from pathlib import Path

from launch.actions import DeclareLaunchArgument, EmitEvent, IncludeLaunchDescription, RegisterEventHandler
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare

from lidar_robot.config import IncompleteHardwareConfig, load_config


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


def navigation_actions(context):
    motion = LaunchConfiguration("enable_motion").perform(context) == "true"
    if motion and LaunchConfiguration("manual_slam_validated").perform(context) != "true":
        raise ValueError("validate controlled movement and manual SLAM before enabling Nav2 motion")
    path, cfg = physical_config(context, motion=motion)
    cfg.require_complete("physical_navigation")
    # RewrittenYaml applies each leaf to both physical costmaps. Footprint needs
    # to remain a ROS string containing the polygon serialization.
    from nav2_common.launch import RewrittenYaml
    parameters = RewrittenYaml(
        source_file=str(root_path() / "config/nav2_physical.yaml"),
        param_rewrites={
            "footprint": json.dumps(cfg.body.footprint),
            "footprint_padding": str(cfg.body.footprint_padding_m),
        },
        convert_types=True,
    )
    autostart = LaunchConfiguration("navigation_autostart").perform(context) == "true"
    return [
        include("robot_bringup", "physical_slam.launch.py",
                config_path=path, enable_motion=LaunchConfiguration("enable_motion")),
        *nav2_actions(parameters, autostart=autostart),
    ]


def nav2_actions(parameters, *, autostart=True):
    # Only launch the navigation servers that have a defined route through
    # velocity smoothing and collision monitoring. There are no docking clients.
    servers = (
        ("nav2_controller", "controller_server", [("cmd_vel", "cmd_vel_nav")]),
        ("nav2_smoother", "smoother_server", []),
        ("nav2_planner", "planner_server", []),
        ("nav2_behaviors", "behavior_server", [("cmd_vel", "cmd_vel_nav")]),
        ("nav2_bt_navigator", "bt_navigator", []),
        ("nav2_velocity_smoother", "velocity_smoother", [("cmd_vel", "cmd_vel_nav")]),
        ("nav2_collision_monitor", "collision_monitor", []),
    )
    return [
        *[Node(package=package, executable=name, name=name, output="screen",
               parameters=[parameters, {"use_sim_time": False}], remappings=remappings)
          for package, name, remappings in servers],
        Node(package="nav2_lifecycle_manager", executable="lifecycle_manager",
             name="lifecycle_manager_physical_navigation", output="screen",
             parameters=[{"autostart": autostart, "node_names": [name for _, name, _ in servers]}]),
    ]
