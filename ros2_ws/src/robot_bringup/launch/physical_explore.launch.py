"""Physical exploration preview. The rover remains inhibited in this profile."""

import math

from launch import LaunchDescription
from launch.actions import OpaqueFunction
from launch_ros.actions import Node

from robot_bringup.physical import config_argument, include, physical_config


def _preview_actions(context):
    path, cfg = physical_config(context)
    cfg.require_complete("physical_navigation")
    body = cfg.body
    clearance = max(math.hypot(x, y) for x, y in body.footprint) + body.footprint_padding_m
    return [
        include("robot_bringup", "physical_nav.launch.py", config_path=path, enable_motion="false"),
        Node(package="robot_explorer", executable="explorer_node", output="screen",
             parameters=[{"autonomous": False, "clearance_m": clearance, "use_sim_time": False}]),
    ]


def generate_launch_description():
    return LaunchDescription([config_argument(), OpaqueFunction(function=_preview_actions)])
