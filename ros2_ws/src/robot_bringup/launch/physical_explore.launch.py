"""Physical exploration with separately gated powered autonomous operation."""

import math

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, EmitEvent, OpaqueFunction, RegisterEventHandler
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

from robot_bringup.physical import config_argument, include, motion_argument, physical_config


def _exploration_actions(context):
    motion = LaunchConfiguration("enable_motion").perform(context) == "true"
    autonomous = LaunchConfiguration("autonomous").perform(context) == "true"
    manual_validated = LaunchConfiguration("manual_slam_validated").perform(context) == "true"
    if motion != autonomous or (autonomous and not manual_validated):
        raise ValueError("powered exploration requires autonomous, enable_motion and manual_slam_validated")
    path, cfg = physical_config(context, motion=motion)
    cfg.require_complete("physical_navigation")
    body = cfg.body
    clearance = max(math.hypot(x, y) for x, y in body.footprint) + body.footprint_padding_m
    parameters = {"autonomous": autonomous, "clearance_m": clearance, "use_sim_time": False}
    if autonomous:
        parameters.update(prepare_motion_service="/physical_base/prepare_autonomous_motion",
                          stop_motion_service="/physical_base/stop",
                          physical_nav_manager="/lifecycle_manager_physical_navigation")
    explorer = Node(package="robot_explorer", executable="explorer_node", output="screen",
                    parameters=[parameters])
    actions = [
        include("robot_bringup", "physical_nav.launch.py", config_path=path,
                enable_motion=str(motion).lower(), manual_slam_validated=str(manual_validated).lower(),
                navigation_autostart=str(not autonomous).lower()),
        explorer,
    ]
    if autonomous:
        actions.insert(0, RegisterEventHandler(OnProcessExit(target_action=explorer, on_exit=[
            EmitEvent(event=Shutdown(reason="physical autonomous explorer exited")),
        ])))
    return actions


def generate_launch_description():
    return LaunchDescription([
        config_argument(), motion_argument(),
        DeclareLaunchArgument("manual_slam_validated", default_value="false", choices=["false", "true"]),
        DeclareLaunchArgument("autonomous", default_value="false", choices=["false", "true"]),
        OpaqueFunction(function=_exploration_actions),
    ])
