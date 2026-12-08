#!/usr/bin/env python3
"""Measure recorded startup planning on the Pi without starting ROS or motors."""

import argparse
import cProfile
import json
import math
from pathlib import Path
import platform
import pstats
import statistics
import sys
import time

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "src"))

from lidar_robot.directional_navigation import (  # noqa: E402
    SEARCH_BUDGET_S, DirectionalPlanner, Grid, _collision_rows, _kernel,
)
from lidar_robot.recovery_geometry import AxleEnvelope  # noqa: E402
from lidar_robot.validated_geometry import ValidatedGeometry  # noqa: E402


def load_scene(profile_path):
    import yaml

    profile = ValidatedGeometry.load(profile_path)
    config = yaml.safe_load((ROOT / "config/nav2_physical.yaml").read_text())
    monitor = config["collision_monitor"]["ros__parameters"]
    hard = profile.hard_stop_polygons(monitor["VelocityPolygonHardStop"])
    slow = monitor["VelocityPolygonSlow"]

    def envelope(name):
        xs, ys = zip(*(json.loads(hard[name]) + json.loads(slow[name]["points"])))
        return AxleEnvelope(min(xs), max(xs), min(ys), max(ys), 0.0)

    data = json.loads((ROOT / "tests/fixtures/directional_startup.json").read_text())
    grid = data["global_grid"]
    cells = tuple(value for value, count in grid.pop("rows_rle") for _ in range(count))
    return (Grid(data=cells, **grid), profile, envelope("forward"),
            {-1: envelope("rotate_right"), 1: envelope("rotate_left")}, data["start"], data["goals"])


def clear_caches():
    _kernel.cache_clear()
    _collision_rows.cache_clear()


def run_goal(geometry, start, goal):
    began = time.monotonic()
    path, reason = DirectionalPlanner(*geometry).plan(
        start, goal, verified_spin=True, frontier_viewpoint=True, deadline=began + SEARCH_BUDGET_S)
    return (time.monotonic() - began) * 1000, reason, len(path)


def summarize(mode, index, goal, samples):
    times = sorted(ms for ms, _, _ in samples)
    successes = sum(status == "clear" and count > 0 for _, status, count in samples)
    return {
        "cache": mode, "goal_index": index, "goal": goal, "trials": len(samples),
        "p50_ms": round(statistics.median(times), 2),
        "p95_ms": round(times[math.ceil(0.95 * len(times)) - 1], 2),
        "max_ms": round(times[-1], 2), "successes": successes,
        "success_rate": successes / len(samples),
        "over_deadline": sum(ms > 1000 * SEARCH_BUDGET_S for ms in times),
        "reasons": {reason: sum(status == reason for _, status, _ in samples)
                    for reason in sorted({status for _, status, _ in samples})},
    }


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--profile", required=True, type=Path, help="Approved geometry profile used on the Pi")
    parser.add_argument("--trials", type=int, default=20, help="Requests per goal and cache mode")
    parser.add_argument("--max-p95-ms", type=float, help="Fail if any group exceeds this performance target")
    parser.add_argument("--cpu-profile", action="store_true", help="Print a separate cold cProfile run")
    args = parser.parse_args()
    if args.trials < 1 or (args.max_p95_ms is not None
                           and (not math.isfinite(args.max_p95_ms) or args.max_p95_ms <= 0)):
        parser.error("trials and latency target must be positive")
    grid, profile, forward, turns, start, goals = load_scene(args.profile)
    geometry = grid, profile, forward, turns
    print(json.dumps({"platform": platform.machine(), "python": platform.python_version(),
                      "production_budget_ms": SEARCH_BUDGET_S * 1000, "grid": [grid.width, grid.height]}))
    passed = True
    for mode in ("cold", "geometry-warm", "warm"):
        clear_caches()
        if mode != "cold":
            for goal in goals:
                run_goal(geometry, start, goal)
        for index, goal in enumerate(goals, 1):
            samples = []
            for _ in range(args.trials):
                if mode == "cold":
                    clear_caches()
                elif mode == "geometry-warm":
                    _collision_rows.cache_clear()
                samples.append(run_goal(geometry, start, goal))
            summary = summarize(mode, index, goal, samples)
            print(json.dumps(summary), flush=True)
            passed &= summary["successes"] == args.trials and summary["over_deadline"] == 0
            if args.max_p95_ms is not None:
                passed &= summary["p95_ms"] <= args.max_p95_ms
    if args.cpu_profile:
        clear_caches()
        with cProfile.Profile() as profiler:
            run_goal(geometry, start, goals[0])
        pstats.Stats(profiler).sort_stats("cumulative").print_stats(20)
    return 0 if passed else 1


if __name__ == "__main__":
    raise SystemExit(main())
