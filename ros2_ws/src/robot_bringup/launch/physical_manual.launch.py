"""Manual LiDAR mapping with the independent physical safety chain."""

import json
import os

from pathlib import Path
from tempfile import TemporaryDirectory

from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, EmitEvent, GroupAction, OpaqueFunction,
                            RegisterEventHandler, SetEnvironmentVariable, TimerAction)
from launch.event_handlers import OnProcessExit, OnShutdown
from launch.events import Shutdown
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from nav2_common.launch import RewrittenYaml
import yaml

from lidar_robot.manual_speed import ManualSpeed
from robot_bringup.physical import (
    config_argument, include, motion_argument, navigation_geometry, physical_config, root_path,
)


def _actions(context):
    powered = LaunchConfiguration("enable_motion").perform(context) == "true"
    supervised = LaunchConfiguration("manual_mode").perform(context) == "supervised"
    commissioning = LaunchConfiguration("speed_validation").perform(context) == "true"
    if supervised and (not powered or commissioning):
        raise ValueError("supervised mode requires powered operation at approved speeds; use protected mode for speed validation")
    path, cfg = physical_config(context, motion=powered)
    actions = [include("robot_bringup", "physical_slam.launch.py",
                       config_path=path, enable_motion=str(powered).lower())]
    if not powered:
        return actions
    if os.environ.get("EE403W_WHEEL_FEEDBACK") != "1":
        raise ValueError("powered manual launch requires the approved V5 wheel feedback setup")
    profile_path, profile = navigation_geometry(cfg, use_profile=True, require_profile=True)
    speed_file = LaunchConfiguration("manual_speed_profile").perform(context)
    snapshot = None
    if speed_file:
        snapshot = TemporaryDirectory(prefix="ee403w-manual-speed-")
        frozen = Path(snapshot.name) / "profile.json"
        frozen.write_bytes(Path(speed_file).expanduser().read_bytes())
        speed_file = str(frozen)
    speed = ManualSpeed.load(speed_file, commissioning=commissioning)
    if speed_file:
        if (cfg.limits.max_linear_mps < max(speed.forward, speed.reverse)
                or cfg.limits.max_angular_rps < speed.angular or cfg.limits.max_duty_permille != 500):
            raise ValueError("higher-speed TOML must cover profile caps and retain 500 permille")
        profile = speed.apply_stops(profile)
        actions = [RegisterEventHandler(OnShutdown(on_shutdown=lambda _, __: snapshot.cleanup())), GroupAction([
            SetEnvironmentVariable("EE403W_INTERNAL_MANUAL_SPEED_FILE", speed_file),
            SetEnvironmentVariable("EE403W_INTERNAL_SPEED_VALIDATION", str(commissioning).lower()),
            *actions,
        ])]
    source = root_path() / "config/nav2_physical.yaml"
    stop = yaml.safe_load(source.read_text())["collision_monitor"]["ros__parameters"]["VelocityPolygonHardStop"]
    prefix = "collision_monitor.ros__parameters."
    stop_points = profile.hard_stop_polygons(stop, retain_legacy=not speed_file or commissioning)
    rewrites = {
        prefix + "VelocityPolygonHardStop." + key + ".points": points
        for key, points in stop_points.items()
    }
    if speed_file:
        hard = prefix + "VelocityPolygonHardStop."
        for direction in ("forward", "backward", "rotate_left", "rotate_right"):
            if direction != "rotate_right":
                rewrites[hard + direction + ".theta_max"] = str(speed.angular)
            if direction != "rotate_left":
                rewrites[hard + direction + ".theta_min"] = str(-speed.angular)
        rewrites[hard + "forward.linear_max"] = str(speed.forward)
        rewrites[hard + "backward.linear_min"] = str(-speed.reverse)
    envelope = profile.envelope
    # Same axis-aligned padding used for the former costmap footprint.
    footprint = json.dumps([
        [envelope.front + envelope.margin, envelope.left + envelope.margin],
        [envelope.front + envelope.margin, envelope.right - envelope.margin],
        [envelope.rear - envelope.margin, envelope.right - envelope.margin],
        [envelope.rear - envelope.margin, envelope.left + envelope.margin],
    ])
    params = RewrittenYaml(source_file=str(source), param_rewrites=rewrites, convert_types=True)
    collision_policy = {
        "FootprintApproach.points": footprint,
        "polygons": ["VelocityPolygonHardStop", "FootprintApproach"],
        # Keep publishing fresh zero decisions during ordinary holds.
        "stop_pub_timeout": 86400.0,
    }
    if supervised:
        # Leave the monitor enabled, including its scan and TF failure stop.
        # A disabled polygon keeps the parameter a typed ROS string array.
        collision_policy.update({
            "polygons": ["VelocityPolygonHardStop"],
            "VelocityPolygonHardStop.enabled": False,
        })
    nodes = [
        Node(package="nav2_velocity_smoother", executable="velocity_smoother", name="velocity_smoother",
             parameters=[params, {"max_velocity": [speed.forward, 0.0, speed.angular],
                                  "min_velocity": [-speed.reverse, 0.0, -speed.angular]}], remappings=[("cmd_vel", "cmd_vel_nav"),
                                            ("cmd_vel_smoothed", "cmd_vel_smoothed_raw")]),
        Node(package="robot_base_bridge", executable="physical_twist_governor",
             parameters=[{"track_width_m": cfg.drivetrain.track_width_m, "geometry_profile": profile_path,
                          "axis_only": bool(speed_file)}]),
        Node(package="nav2_collision_monitor", executable="collision_monitor", name="collision_monitor",
             parameters=[params, collision_policy]),
        Node(package="nav2_lifecycle_manager", executable="lifecycle_manager", name="manual_lifecycle",
             parameters=[{"autostart": True, "node_names": ["velocity_smoother", "collision_monitor"]}]),
        Node(package="robot_base_bridge", executable="manual_receiver",
             parameters=[{"manual_speed_profile": speed_file, "speed_validation": commissioning,
                          "supervised": supervised}]),
    ]
    return actions + [
        *[RegisterEventHandler(OnProcessExit(target_action=node, on_exit=[
            EmitEvent(event=Shutdown(reason="manual safety process exited"))
        ])) for node in nodes],
        TimerAction(period=2.0, actions=nodes),
    ]


def generate_launch_description():
    return LaunchDescription([
        config_argument(), motion_argument(), DeclareLaunchArgument("manual_speed_profile", default_value=""),
        DeclareLaunchArgument("manual_mode", default_value="protected", choices=["protected", "supervised"]),
        DeclareLaunchArgument("speed_validation", default_value="false", choices=["false", "true"]),
        OpaqueFunction(function=_actions),
    ])
