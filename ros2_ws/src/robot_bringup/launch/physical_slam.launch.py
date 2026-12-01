"""Physical hardware plus SLAM Toolbox, the sole owner of map -> odom."""

from launch import LaunchDescription
from launch.substitutions import LaunchConfiguration

from robot_bringup.physical import config_argument, include, motion_argument, root_path


def generate_launch_description():
    return LaunchDescription([
        config_argument(), motion_argument(),
        include("robot_bringup", "physical_hardware.launch.py",
                config_path=LaunchConfiguration("config_path"),
                enable_motion=LaunchConfiguration("enable_motion"), probe_only="false"),
        include("slam_toolbox", "online_async_launch.py",
                slam_params_file=str(root_path() / "config/slam_toolbox_physical.yaml"),
                use_sim_time="false"),
    ])
