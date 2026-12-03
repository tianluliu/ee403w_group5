#!/usr/bin/env python3
"""Compare Jazzy planner plugins in a motor-free, synthetic axle geometry fixture."""

import json
import math
from pathlib import Path
import statistics
import subprocess
import tempfile
import time

from ament_index_python.packages import get_package_prefix, get_package_share_directory
from geometry_msgs.msg import PoseStamped, TransformStamped
from lifecycle_msgs.msg import Transition
from lifecycle_msgs.srv import ChangeState
from nav2_msgs.action import ComputePathToPose
from nav_msgs.msg import OccupancyGrid
import rclpy
from rclpy.action import ActionClient
from rclpy.qos import DurabilityPolicy, QoSProfile
from tf2_ros import StaticTransformBroadcaster
import yaml


def run(folder):
    namespace = "physical_planner_comparison"
    root = Path(__file__).resolve().parents[1]
    config = yaml.safe_load((root / "config/nav2_physical.yaml").read_text())
    costmap = config["global_costmap"]["global_costmap"]["ros__parameters"]
    costmap.update(footprint="[[0.40,0.20],[0.40,-0.18],[-0.10,-0.18],[-0.10,0.20]]",
                   footprint_padding=0.02, plugins=["static_layer", "inflation_layer"])
    planner = config["planner_server"]["ros__parameters"]
    primitives = (Path(get_package_share_directory("nav2_smac_planner"))
                  / "sample_primitives/5cm_resolution/0.5m_turning_radius/diff/output.json")
    planner.update(planner_plugins=["GridBased", "Lattice"], Lattice={
        "plugin": "nav2_smac_planner::SmacPlannerLattice",
        "lattice_filepath": str(primitives),
        "allow_reverse_expansion": False,
        "allow_unknown": False,
        "tolerance": 0.08,
    })
    planner["GridBased"].update(allow_unknown=False, tolerance=0.08)
    params = folder / "planner.yaml"
    params.write_text(yaml.safe_dump({namespace: {
        "planner_server": config["planner_server"], "global_costmap": config["global_costmap"],
    }}))
    binary = Path(get_package_prefix("nav2_planner")) / "lib/nav2_planner/planner_server"
    command = [str(binary), "--ros-args", "--params-file", str(params),
               "-r", f"__ns:=/{namespace}", "-r", f"/map:=/{namespace}/map",
               "-r", f"/tf_static:=/{namespace}/tf_static", "-r", f"/tf:=/{namespace}/tf"]
    rclpy.init(args=["--ros-args", "-r", f"/tf_static:=/{namespace}/tf_static"])
    node = rclpy.create_node("planner_fixture", namespace=namespace)

    def wait(future):
        rclpy.spin_until_future_complete(node, future, timeout_sec=10)
        if not future.done():
            raise RuntimeError("Planner fixture timed out")
        return future.result()

    def endpoint(x, y, yaw):
        pose = PoseStamped()
        pose.header.frame_id = "map"
        pose.header.stamp = node.get_clock().now().to_msg()
        pose.pose.position.x, pose.pose.position.y = x, y
        pose.pose.orientation.z, pose.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
        return pose

    with (folder / "planner.log").open("w") as logfile, subprocess.Popen(
            command, stdout=logfile, stderr=subprocess.STDOUT) as process:
        try:
            map_pub = node.create_publisher(OccupancyGrid, "map", QoSProfile(
                depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
            tf = StaticTransformBroadcaster(node)
            axle = TransformStamped(child_frame_id="base_link")
            axle.header.frame_id = "map"
            axle.transform.rotation.w = 1.0
            axle.transform.translation.x, axle.transform.translation.y = 0.75, 1.5
            tf.sendTransform(axle)
            grid = OccupancyGrid()
            grid.header.frame_id = "map"
            grid.info.resolution = 0.05
            grid.info.width, grid.info.height = 80, 60
            grid.info.origin.orientation.w = 1.0
            # A wide room around a rectangular obstacle. Its far end contains
            # a 0.55 m wide bay, adequate for translation but not a half-turn.
            grid.data = [100 if x in (0, 79) or y in (0, 59)
                         or (30 <= x <= 44 and 24 <= y <= 36)
                         or (60 <= x <= 75 and y in (24, 36))
                         or (x == 75 and 24 <= y <= 36) else 0
                         for y in range(60) for x in range(80)]
            map_pub.publish(grid)
            state = node.create_client(ChangeState, "planner_server/change_state")
            if not state.wait_for_service(timeout_sec=10):
                raise RuntimeError("Planner failed to start")
            for step in (Transition.TRANSITION_CONFIGURE, Transition.TRANSITION_ACTIVATE):
                if not wait(state.call_async(ChangeState.Request(transition=Transition(id=step)))).success:
                    raise RuntimeError("Planner lifecycle transition failed")
            client = ActionClient(node, ComputePathToPose, "compute_path_to_pose")
            if not client.wait_for_server(timeout_sec=5):
                raise RuntimeError("Planner action unavailable")
            for name, goal in (("open", (1.10, 1.50, 0.0)),
                               ("detour", (2.70, 1.50, 0.0)),
                               ("bay_heading", (3.44, 1.52, math.pi))):
                for plugin in ("GridBased", "Lattice"):
                    trials = []
                    for _ in range(10):
                        request = ComputePathToPose.Goal(start=endpoint(0.75, 1.50, 0.0),
                                                          goal=endpoint(*goal), use_start=True,
                                                          planner_id=plugin)
                        before = time.monotonic()
                        handle = wait(client.send_goal_async(request))
                        result = wait(handle.get_result_async()).result
                        duration = 1000 * (time.monotonic() - before)
                        path = result.path.poses
                        length = sum(math.hypot(b.pose.position.x - a.pose.position.x,
                                                b.pose.position.y - a.pose.position.y)
                                     for a, b in zip(path, path[1:]))
                        trials.append((duration, result.error_code, length, len(path)))
                    yield {"case": name, "planner": plugin, "trials": len(trials),
                           "median_round_trip_ms": statistics.median(t[0] for t in trials),
                           "error_codes": sorted({t[1] for t in trials}),
                           "length_m": trials[-1][2], "poses": trials[-1][3]}
        finally:
            process.terminate()
            node.destroy_node()
            rclpy.try_shutdown()


if __name__ == "__main__":
    with tempfile.TemporaryDirectory(prefix="rover-planner-") as temporary:
        folder = Path(temporary)
        try:
            print(json.dumps(list(run(folder)), indent=2))
        except RuntimeError:
            print((folder / "planner.log").read_text())
            raise
