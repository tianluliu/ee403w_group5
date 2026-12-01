"""Real Uno and C1. Probe mode publishes raw data before geometry is measured."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction

from robot_bringup.physical import config_argument, hardware_actions, motion_argument


def generate_launch_description():
    return LaunchDescription([
        config_argument(), motion_argument(),
        DeclareLaunchArgument("probe_only", default_value="false", choices=["false", "true"]),
        OpaqueFunction(function=hardware_actions),
    ])
