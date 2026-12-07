"""Heading-aware frontier fallback over the robot's observed occupancy grid."""

from collections import deque
from dataclasses import replace
from functools import lru_cache
import math

from .exploration import evaluate_physical_frontiers


_HEADING_STEP = math.pi / 4
_DIRECTIONS = tuple((round(math.cos(i * _HEADING_STEP)), round(math.sin(i * _HEADING_STEP)))
                    for i in range(8))


def clear_axle_pose(grid, cell, yaw_rad, envelope, *, snap_rad=0.0,
                    offset_m=(0.0, 0.0), recenter=False):
    """Require known free space over the padded body and optional heading snap."""
    resolution = grid.resolution_m
    samples = max(1, math.ceil(abs(snap_rad) / math.radians(5)))
    half_cell = resolution / 2
    # Midpoint sampling needs the intervening corner arc. Model occupied
    # cells as squares and include the sweep to the lattice center separately.
    padding = envelope.margin + envelope.clearance_radius * abs(snap_rad) / (2 * samples)
    rear, front = envelope.rear - padding, envelope.front + padding
    right, left = envelope.right - padding, envelope.left + padding
    radius = math.ceil((envelope.clearance_radius + padding + resolution) / resolution)
    ox, oy = offset_m
    shift_x, shift_y = (-ox, -oy) if recenter else (0.0, 0.0)
    for sample in range(samples):
        yaw = yaw_rad + (sample + 0.5) * snap_rad / samples
        cosine, sine = math.cos(yaw), math.sin(yaw)
        extent = half_cell * (abs(cosine) + abs(sine))
        shift_fore = cosine * shift_x + sine * shift_y
        shift_left = -sine * shift_x + cosine * shift_y
        corners = [(cosine * x - sine * y, sine * x + cosine * y)
                   for x in (rear, front) for y in (right, left)]
        xmin = min(x for x, _ in corners) + min(0.0, shift_x) - half_cell
        xmax = max(x for x, _ in corners) + max(0.0, shift_x) + half_cell
        ymin = min(y for _, y in corners) + min(0.0, shift_y) - half_cell
        ymax = max(y for _, y in corners) + max(0.0, shift_y) + half_cell
        for dy in range(-radius, radius + 1):
            for dx in range(-radius, radius + 1):
                px, py = dx * resolution - ox, dy * resolution - oy
                fore = cosine * px + sine * py
                side = -sine * px + cosine * py
                if (xmin <= px <= xmax and ymin <= py <= ymax
                        and rear + min(0.0, shift_fore) - extent <= fore <= front + max(0.0, shift_fore) + extent
                        and right + min(0.0, shift_left) - extent <= side <= left + max(0.0, shift_left) + extent):
                    x, y = cell[0] + dx, cell[1] + dy
                    if not grid.in_bounds(x, y) or not grid.is_free(x, y):
                        return False
    return True


@lru_cache(maxsize=32)
def _swept_stencils(envelope, resolution):
    """Cell offsets for forward and signed 45-degree sweeps."""
    extra = resolution / math.sqrt(2)
    radius = math.ceil((envelope.clearance_radius + 2 * resolution) / resolution)

    def stencil(samples, rear, front, pad):
        side_right = envelope.right - pad
        side_left = envelope.left + pad
        rotations = [(math.cos(theta), math.sin(theta)) for theta in samples]
        return tuple((dx, dy) for dy in range(-radius, radius + 1)
                     for dx in range(-radius, radius + 1)
                     if any(rear - pad <= (c * dx + s * dy) * resolution <= front + pad
                            and side_right <= (-s * dx + c * dy) * resolution <= side_left
                            for c, s in rotations))

    stencils = []
    for heading, (dx, dy) in enumerate(_DIRECTIONS):
        yaw = heading * _HEADING_STEP
        step = math.hypot(dx, dy) * resolution
        rotation_increment = _HEADING_STEP / 8
        rotation_samples = [yaw + (j + 0.5) * rotation_increment for j in range(8)]
        translation_pad = envelope.margin + extra
        rotation_pad = translation_pad + envelope.clearance_radius * rotation_increment / 2
        stencils.append((
            stencil([yaw], envelope.rear, envelope.front + step, translation_pad),
            stencil(rotation_samples, envelope.rear, envelope.front, rotation_pad),
        ))
    return tuple(stencils)


def reachable_headings(grid, start, yaw_rad, envelope, offset_m=(0.0, 0.0)):
    """Return reachable SE(2) lattice states using only known-clear map cells."""
    rows = [sum(1 << x for x in range(grid.width) if grid.is_free(x, y))
            for y in range(grid.height)]
    stencils = _swept_stencils(envelope, grid.resolution_m)

    @lru_cache(maxsize=None)
    def safe_row(heading, primitive, y):
        row = (1 << grid.width) - 1
        for dx, dy in stencils[heading][primitive]:
            if not 0 <= y + dy < grid.height:
                return 0
            source = rows[y + dy]
            row &= source >> dx if dx >= 0 else source << -dx
            if row == 0:
                break
        return row

    def edge(x, y, heading, primitive):
        return grid.in_bounds(x, y) and safe_row(heading, primitive, y) & (1 << x)

    x, y = start
    # Check the actual entry sweep to each heading. A nearby bin can be
    # reachable but boxed in by the conservative discrete edge stencils.
    pending = deque()
    for index in range(len(_DIRECTIONS)):
        snap = math.remainder(index * _HEADING_STEP - yaw_rad, math.tau)
        if clear_axle_pose(grid, start, yaw_rad, envelope, snap_rad=snap,
                           offset_m=offset_m, recenter=True):
            pending.append((x, y, index))
    seen = set(pending)
    while pending:
        x, y, heading = pending.popleft()
        dx, dy = _DIRECTIONS[heading]
        clockwise = (heading - 1) % 8
        for next_state, check_heading, primitive in (
            ((x + dx, y + dy, heading), heading, 0),
            ((x, y, (heading + 1) % 8), heading, 1),
            ((x, y, clockwise), clockwise, 1),
        ):
            if (next_state not in seen and grid.in_bounds(*next_state[:2])
                    and edge(x, y, check_heading, primitive)):
                seen.add(next_state)
                pending.append(next_state)
    return seen


def evaluate_axle_frontiers(grid, start, yaw_rad, envelope, *, min_cluster_size,
                            standoff_m, information_radius_m, stage, offset_m=(0.0, 0.0)):
    """Find goals excluded by circular inflation and verify a reachable heading."""
    clusters, candidates = evaluate_physical_frontiers(
        grid, start, clearance_m=max(-envelope.right, envelope.left) + envelope.margin,
        min_cluster_size=min_cluster_size, standoff_m=standoff_m,
        information_radius_m=information_radius_m, stage=stage,
    )
    if not candidates:
        return clusters, ()
    states = stage("axle_heading_reachability", reachable_headings, grid, start, yaw_rad, envelope, offset_m)
    headings = {}
    for x, y, heading in states:
        # A 360-degree sensor does not obtain a new vantage from an
        # in-place rotation or a goal already inside Nav2's tolerance.
        if math.dist((x, y), start) * grid.resolution_m > 0.15:
            headings.setdefault((x, y), []).append(heading)

    def visible(start_cell, frontier):
        dx, dy = frontier[0] - start_cell[0], frontier[1] - start_cell[1]
        steps = max(abs(dx), abs(dy), 1)
        return all(grid.is_free(round(start_cell[0] + dx * i / steps),
                                round(start_cell[1] + dy * i / steps))
                   for i in range(1, steps))

    def viewpoint(goal):
        cluster = next(cluster for cluster in clusters if cluster.centroid == goal.frontier_centroid)
        # Seek a vantage within the configured obstacle observation range.
        # A corridor can leave a metre or more between the last reachable
        # axle pose and the center of the next frontier.
        limit = 2.5 / grid.resolution_m
        nearby = sorted((cell for cell in headings if math.dist(cell, goal.cell) <= limit),
                        key=lambda cell: (math.dist(cell, goal.cell), cell))
        for cell in nearby:
            frontier = min(cluster.cells, key=lambda end: (math.dist(end, cell), end))
            if math.dist(cell, frontier) <= limit and visible(cell, frontier):
                return cell
        return None

    ranked = []
    assigned = set()
    for item in candidates:
        cell = item.goal.cell if item.goal.cell in headings else viewpoint(item.goal)
        if cell is None:
            continue
        if cell in assigned:
            continue
        assigned.add(cell)
        desired = item.goal.yaw_rad
        orientations = headings[cell]
        heading = min(orientations, key=lambda k: abs(math.remainder(k * _HEADING_STEP - desired, math.tau)))
        ranked.append(replace(item, goal=replace(item.goal, cell=cell, yaw_rad=heading * _HEADING_STEP)))
    return clusters, tuple(ranked)
