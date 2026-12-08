"""Manual LiDAR mapping with the independent physical safety chain."""

import json
import os

from launch import LaunchDescription
from launch.actions import EmitEvent, OpaqueFunction, RegisterEventHandler, TimerAction
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from nav2_common.launch import RewrittenYaml
import yaml

from robot_bringup.physical import (
    config_argument, include, motion_argument, navigation_geometry, physical_config, root_path,
)


def _actions(context):
    powered = LaunchConfiguration("enable_motion").perform(context) == "true"
    path, cfg = physical_config(context, motion=powered)
    actions = [include("robot_bringup", "physical_slam.launch.py",
                       config_path=path, enable_motion=str(powered).lower())]
    if not powered:
        return actions
    if os.environ.get("EE403W_WHEEL_FEEDBACK") != "1":
        raise ValueError("powered manual launch requires the approved V5 wheel feedback setup")
    profile_path, profile = navigation_geometry(cfg, use_profile=True, require_profile=True)
    source = root_path() / "config/nav2_physical.yaml"
    stop = yaml.safe_load(source.read_text())["collision_monitor"]["ros__parameters"]["VelocityPolygonHardStop"]
    prefix = "collision_monitor.ros__parameters."
    rewrites = {
        prefix + "VelocityPolygonHardStop." + key + ".points": points
        for key, points in profile.hard_stop_polygons(stop).items()
    }
    envelope = profile.envelope
    # Same axis-aligned padding used for the former costmap footprint.
    footprint = json.dumps([
        [envelope.front + envelope.margin, envelope.left + envelope.margin],
        [envelope.front + envelope.margin, envelope.right - envelope.margin],
        [envelope.rear - envelope.margin, envelope.right - envelope.margin],
        [envelope.rear - envelope.margin, envelope.left + envelope.margin],
    ])
    params = RewrittenYaml(source_file=str(source), param_rewrites=rewrites, convert_types=True)
    nodes = [
        Node(package="nav2_velocity_smoother", executable="velocity_smoother", name="velocity_smoother",
             parameters=[params], remappings=[("cmd_vel", "cmd_vel_nav"),
                                            ("cmd_vel_smoothed", "cmd_vel_smoothed_raw")]),
        Node(package="robot_base_bridge", executable="physical_twist_governor",
             parameters=[{"track_width_m": cfg.drivetrain.track_width_m, "geometry_profile": profile_path}]),
        Node(package="nav2_collision_monitor", executable="collision_monitor", name="collision_monitor",
             parameters=[params, {"FootprintApproach.points": footprint,
                                  "polygons": ["VelocityPolygonHardStop", "FootprintApproach"],
                                  # Jazzy otherwise stops publishing fresh zeros after two seconds.
                                  # This affects only zero output, not any freshness watchdog.
                                  "stop_pub_timeout": 86400.0}]),
        Node(package="nav2_lifecycle_manager", executable="lifecycle_manager", name="manual_lifecycle",
             parameters=[{"autostart": True, "node_names": ["velocity_smoother", "collision_monitor"]}]),
        Node(package="robot_base_bridge", executable="manual_receiver"),
    ]
    return actions + [
        *[RegisterEventHandler(OnProcessExit(target_action=node, on_exit=[
            EmitEvent(event=Shutdown(reason="manual safety process exited"))
        ])) for node in nodes],
        TimerAction(period=2.0, actions=nodes),
    ]


def generate_launch_description():
    return LaunchDescription([config_argument(), motion_argument(), OpaqueFunction(function=_actions)])
