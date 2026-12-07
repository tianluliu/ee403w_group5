"""Physical navigation with measured costmap footprint and collision monitoring."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction

from robot_bringup.physical import config_argument, motion_argument, navigation_actions


def generate_launch_description():
    return LaunchDescription([
        config_argument(), motion_argument(),
        DeclareLaunchArgument("manual_slam_validated", default_value="false", choices=["false", "true"]),
        DeclareLaunchArgument("navigation_autostart", default_value="true", choices=["false", "true"]),
        DeclareLaunchArgument("physical_backup", default_value="false", choices=["false", "true"]),
        DeclareLaunchArgument("calibration_only", default_value="false", choices=["false", "true"]),
        OpaqueFunction(function=navigation_actions),
    ])
