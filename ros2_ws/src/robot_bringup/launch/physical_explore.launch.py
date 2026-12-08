"""Physical exploration with separately gated powered autonomous operation."""

import json
import math
import os
from dataclasses import astuple

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, EmitEvent, OpaqueFunction, RegisterEventHandler
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

from lidar_robot.recovery_geometry import AxleEnvelope
from robot_bringup.physical import (config_argument, include, motion_argument, navigation_geometry,
                                    physical_config)


def _exploration_actions(context):
    motion = LaunchConfiguration("enable_motion").perform(context) == "true"
    autonomous = LaunchConfiguration("autonomous").perform(context) == "true"
    manual_validated = LaunchConfiguration("manual_slam_validated").perform(context) == "true"
    if motion != autonomous or (autonomous and not manual_validated):
        raise ValueError("powered exploration requires autonomous, enable_motion and manual_slam_validated")
    path, cfg = physical_config(context, motion=motion)
    cfg.require_complete("physical_navigation")
    _, profile = navigation_geometry(cfg, use_profile=True, require_profile=autonomous)
    if profile:
        envelope = profile.envelope
    else:
        xs, ys = zip(*cfg.body.footprint)
        envelope = AxleEnvelope(min(xs), max(xs), min(ys), max(ys), cfg.body.footprint_padding_m)
    parameters = {"autonomous": autonomous, "clearance_m": envelope.clearance_radius,
                  "axle_frontier_geometry": json.dumps(astuple(envelope)), "use_sim_time": False}
    if autonomous:
        decision = float(LaunchConfiguration("decision_period_s").perform(context))
        if not math.isfinite(decision) or decision <= 0:
            raise ValueError("decision_period_s must be positive and finite")
        if os.environ.get("EE403W_WHEEL_FEEDBACK") == "1":
            # Leave a known-free stopping sweep between the axle goal and
            # the frontier. The extra cell covers grid discretization.
            parameters["directional_frontiers"] = True
            parameters["standoff_m"] = max(0.20, envelope.front + envelope.margin + profile.forward_stop_m + 0.05)
        parameters.update(decision_period_s=decision, persistence_checks=2, settle_time_s=0.5,
                          failure_suppression_s=9.0,
                          prepare_motion_service="/physical_base/prepare_autonomous_motion",
                          stop_motion_service="/physical_base/stop",
                          readiness_topic="/physical/timing",
                          revoke_motion_service="/physical_base/revoke_autonomous_motion")
    explorer = Node(package="robot_explorer", executable="explorer_node", output="screen",
                    parameters=[parameters])
    actions = [
        include("robot_bringup", "physical_nav.launch.py", config_path=path,
                enable_motion=str(motion).lower(), manual_slam_validated=str(manual_validated).lower(),
                navigation_autostart=str(not autonomous).lower(), physical_backup=str(autonomous).lower()),
        explorer,
    ]
    if autonomous:
        directional = parameters.get("directional_frontiers", False)
        readiness = Node(package="robot_explorer", executable="physical_readiness_node", output="screen",
                         parameters=[{"use_sim_time": False, "require_planner_warmup": directional,
                                      "detailed_timing": not directional}])
        for node, name in ((explorer, "explorer"), (readiness, "readiness monitor")):
            actions.insert(0, RegisterEventHandler(OnProcessExit(target_action=node, on_exit=[
                EmitEvent(event=Shutdown(reason=f"physical {name} exited")),
            ])))
        actions.append(readiness)
    return actions


def generate_launch_description():
    return LaunchDescription([
        config_argument(), motion_argument(),
        DeclareLaunchArgument("manual_slam_validated", default_value="false", choices=["false", "true"]),
        DeclareLaunchArgument("decision_period_s", default_value="0.5"),
        DeclareLaunchArgument("autonomous", default_value="false", choices=["false", "true"]),
        OpaqueFunction(function=_exploration_actions),
    ])
