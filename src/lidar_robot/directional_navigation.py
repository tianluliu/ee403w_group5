"""Grid search with the physical rover's heading-dependent stop envelopes."""

from collections.abc import Sequence
from dataclasses import dataclass
from functools import lru_cache
import heapq
import math
import time

from .recovery_geometry import AxleEnvelope


HEADINGS = tuple((math.atan2(y, x), x, y) for x, y in (
    (1, 0), (2, 1), (1, 1), (1, 2), (0, 1), (-1, 2), (-1, 1), (-2, 1),
    (-1, 0), (-2, -1), (-1, -1), (-1, -2), (0, -1), (1, -2), (1, -1), (2, -1),
))


def heading_delta(a, b):
    return math.remainder(b - a, math.tau)


def _arc_pose(start, turn, length, portion):
    x, y, yaw = start
    half = turn * portion / 2
    travel = length * portion * (math.sin(half) / half if half else 1.0)
    return (x + travel * math.cos(yaw + half), y + travel * math.sin(yaw + half), yaw + 2 * half)


def scan_clear_for_spin(ranges, *, increment, minimum, maximum, laser_offset, radius):
    """Use the scan's full circular coverage to bound all turn orientations."""
    if (not math.isfinite(increment) or not 0 < increment < 0.08
            or not 6.2 <= len(ranges) * increment <= 6.4
            or not math.isfinite(maximum) or not 0 <= minimum < maximum):
        return False
    # Subtract the scan origin's offset to cover any orientation without
    # assuming that the laser is centred. +inf is a clear ray in /scan.
    # Include one beam spacing at the edge of the envelope to account
    # for the angular sampling of a rasterization-boundary return.
    limit = radius + laser_offset + radius * math.sin(increment)
    if maximum <= limit:
        return False
    gap = 0
    for r in (*ranges, *ranges[:math.ceil(0.08 / increment)]):
        if r == math.inf:
            gap += 1
            if gap * increment >= 0.08:
                return False
        elif limit < r <= maximum and r >= minimum:
            gap = 0
        else:
            return False
    return True


@dataclass(frozen=True)
class Grid:
    width: int
    height: int
    resolution: float
    data: Sequence[int]
    origin: tuple = (0.0, 0.0)

    def cell(self, x, y):
        return math.floor((x - self.origin[0]) / self.resolution), math.floor((y - self.origin[1]) / self.resolution)

    def point(self, x, y):
        return self.origin[0] + (x + 0.5) * self.resolution, self.origin[1] + (y + 0.5) * self.resolution


SEARCH_BUDGET_S = 0.9
# Once a safe viewpoint is available, prefer an exact endpoint only within
# bounded additional graph work. Exact-only requests still exhaust the graph.
EXACT_PREFERENCE_EXPANSIONS = 96


@lru_cache(maxsize=512)
def _kernel(rectangle, angle, resolution, travel=0.0, end_angle=None):
    """Return x spans of the same padded rectangle at every sweep sample."""
    pad = resolution / math.sqrt(2) + resolution / 4
    radius = rectangle.clearance_radius + abs(travel) + pad
    reach = math.ceil(radius / resolution)
    arc = end_angle - angle if end_angle is not None else 0.0
    steps = max(1, math.ceil((abs(arc) * radius + abs(travel)) * 2 / resolution))
    rows = [0] * (2 * reach + 1)
    # Compute bounds with the same grouping as AxleEnvelope.contains.
    margin = rectangle.margin + pad
    rear, front = rectangle.rear - margin, rectangle.front + margin
    right, left = rectangle.right - margin, rectangle.left + margin
    direction_x, direction_y = math.cos(angle), math.sin(angle)
    for step in range(steps + 1):
        fraction = step / steps
        yaw = angle + arc * fraction
        c, s = math.cos(yaw), math.sin(yaw)
        dx, dy = travel * fraction * direction_x, travel * fraction * direction_y
        x_min, x_max = (rear, front) if c > 0 else (front, rear)
        y_min, y_max = (right, left) if s < 0 else (left, right)
        inverse_c = 1.0 / c if abs(c) > 1e-15 else 0.0
        inverse_s = -1.0 / s if abs(s) > 1e-15 else 0.0
        for j in range(-reach, reach + 1):
            y = j * resolution - dy
            # Intersect two strips with this horizontal row. Expand by
            # one integer at each end before evaluating the original
            # inequalities so rounding cannot exclude a boundary cell.
            lo, hi = -reach, reach
            along, across = s * y, c * y
            if inverse_c:
                lo = max(lo, math.floor(((x_min - along) * inverse_c + dx) / resolution) - 1)
                hi = min(hi, math.ceil(((x_max - along) * inverse_c + dx) / resolution) + 1)
            elif c == 0 and not rear <= along <= front:
                continue
            if inverse_s:
                lo = max(lo, math.floor(((y_min - across) * inverse_s + dx) / resolution) - 1)
                hi = min(hi, math.ceil(((y_max - across) * inverse_s + dx) / resolution) + 1)
            elif s == 0 and not right <= across <= left:
                continue
            while lo <= hi:
                x = lo * resolution - dx
                if rear <= c * x + along <= front and right <= -s * x + across <= left:
                    break
                lo += 1
            while hi >= lo:
                x = hi * resolution - dx
                if rear <= c * x + along <= front and right <= -s * x + across <= left:
                    break
                hi -= 1
            if lo <= hi:
                rows[j + reach] |= ((1 << (hi - lo + 1)) - 1) << (lo + reach)

    spans = []
    for j, bits in enumerate(rows):
        while bits:
            first = (bits & -bits).bit_length() - 1
            run = bits >> first
            count = (run ^ (run + 1)).bit_length() - 1
            spans.append((j - reach, first - reach, first + count - 1 - reach))
            bits &= ~(((1 << count) - 1) << first)
    return tuple(spans)


@lru_cache(maxsize=128)
def _collision_rows(source, width, outside_blocks, spans):
    """Dilate an immutable occupied or unknown raster by one swept kernel."""
    height = len(source)
    full = (1 << width) - 1
    rows = [0] * height
    for dy, left, right in spans:
        first = max(0, -dy)
        last = min(height, height - dy)
        pad = max(0, -left)
        border = 0
        if outside_blocks:
            for j in range(min(first, height)):
                rows[j] = full
            for j in range(max(last, 0), height):
                rows[j] = full
            border = ((1 << pad) - 1) | (((1 << max(0, right)) - 1) << (width + pad))
        shift = left + pad
        strides = []
        size = 1
        while size <= right - left:
            stride = min(size, right - left + 1 - size)
            strides.append(stride)
            size += stride
        for j in range(first, last):
            bits = (source[j + dy] << pad) | border
            for stride in strides:
                bits |= bits >> stride
            rows[j] |= (bits >> shift) & full
    return tuple(rows)


class DirectionalPlanner:
    """A bounded A* search over position and axle heading, without motor output."""

    def __init__(self, grid, profile, forward_hold, turn_hold, *, budget_s=SEARCH_BUDGET_S):
        self.grid = grid
        self.profile = profile
        self.forward_hold = forward_hold
        self.turn_hold = turn_hold
        self.budget_s = budget_s
        occupied_rows, stopping_rows = [], []
        for j in range(grid.height):
            offset = j * grid.width
            occupied = unknown = 0
            for i in range(grid.width):
                value = grid.data[offset + i]
                if value >= 100:
                    occupied |= 1 << i
                elif value < 0:
                    unknown |= 1 << i
            occupied_rows.append(occupied)
            stopping_rows.append(occupied | unknown)
        self._occupied = tuple(occupied_rows)
        self._stopping_occupied = tuple(stopping_rows)
        self._body = profile.envelope
        rear, front, right, left = self._body.straight_bounds(0.0, profile.forward_stop_m)
        self._straight_stop = AxleEnvelope(rear, front, right, left, 0.0)
        self._moves = {}
        self._rotations = {}

    def _mask(self, monitor_kernel, stopping_kernel):
        occupied = _collision_rows(self._occupied, self.grid.width, False, monitor_kernel)
        stopping = _collision_rows(self._stopping_occupied, self.grid.width, True, stopping_kernel)
        return tuple(a | b for a, b in zip(occupied, stopping))

    def _clear_at(self, x, y, source, spans, *, outside_blocks):
        for dy, left, right in spans:
            j = y + dy
            lo, hi = x + left, x + right
            if outside_blocks and not (0 <= j < self.grid.height and 0 <= lo <= hi < self.grid.width):
                return False
            if 0 <= j < self.grid.height and hi >= 0:
                lo = max(0, lo)
                if source[j] & (((1 << (hi - lo + 1)) - 1) << lo):
                    return False
        return True

    def _move_kernels(self, h):
        angle, dx, dy = HEADINGS[h]
        distance = self.grid.resolution * math.hypot(dx, dy)
        return (
            _kernel(self.forward_hold, angle, self.grid.resolution, distance),
            _kernel(self._straight_stop, angle, self.grid.resolution, distance),
        )

    def _move_mask(self, h):
        if h not in self._moves:
            self._moves[h] = self._mask(*self._move_kernels(h))
        return self._moves[h]

    def warm_lattice(self):
        """Compile only the fixed lattice geometry, independent of occupancy."""
        for h, (angle, _, _) in enumerate(HEADINGS):
            self._move_kernels(h)
            for direction in (-1, 1):
                self._turn_kernels(angle, HEADINGS[(h + direction) % len(HEADINGS)][0])

    def _turn_kernels(self, start, end):
        direction = heading_delta(start, end)
        stopping = self.profile.left_stop_rad if direction > 0 else self.profile.right_stop_rad
        end = start + direction
        body_end = end + math.copysign(stopping, direction)
        # Keep the whole signed stopping arc, including across the pi seam.
        return (
            _kernel(self.turn_hold[1 if direction > 0 else -1], start, self.grid.resolution, end_angle=end),
            _kernel(self._body, start, self.grid.resolution, end_angle=body_end),
        )

    def _turn_clear(self, x, y, start, end):
        if abs(heading_delta(start, end)) < 1e-6:
            return True
        # Split the query to preserve the signed sweep across the pi seam.
        delta = heading_delta(start, end)
        steps = max(1, math.ceil(abs(delta) / 0.8))
        for i in range(steps):
            a = start + delta * i / steps
            b = start + delta * (i + 1) / steps
            monitor, stopping = self._turn_kernels(a, b)
            if (not self._clear_at(x, y, self._occupied, monitor, outside_blocks=False)
                    or not self._clear_at(x, y, self._stopping_occupied, stopping, outside_blocks=True)):
                return False
        return True

    def _rolling_alignment_clear(self, start, end, length=0.20):
        """Check a continuous turn from the measured axle pose."""
        yaw = start[2]
        resolution = self.grid.resolution
        delta = heading_delta(yaw, end)
        count = math.ceil((length + abs(delta) * self.forward_hold.clearance_radius) / (resolution / 2))
        pad = resolution / math.sqrt(2) + resolution / 4

        def clear(rectangle, cx, cy, angle, unknown_blocks):
            radius = rectangle.clearance_radius + pad
            xmin, ymin = self.grid.cell(cx - radius, cy - radius)
            xmax, ymax = self.grid.cell(cx + radius, cy + radius)
            c, s = math.cos(angle), math.sin(angle)
            rows = self._stopping_occupied if unknown_blocks else self._occupied
            for j in range(ymin, ymax + 1):
                for i in range(xmin, xmax + 1):
                    inside = 0 <= i < self.grid.width and 0 <= j < self.grid.height
                    if not (rows[j] & (1 << i) if inside else unknown_blocks):
                        continue
                    px, py = self.grid.point(i, j)
                    dx, dy = px - cx, py - cy
                    if rectangle.contains(c * dx + s * dy, -s * dx + c * dy, extra=pad):
                        return False
            return True

        for i in range(count + 1):
            cx, cy, angle = _arc_pose(start, delta, length, i / count)
            if (not clear(self.forward_hold, cx, cy, angle, False)
                    or not clear(self._straight_stop, cx, cy, angle, True)):
                return False
        return True

    def _rolling_departures(self, start, headings):
        """Bridge from a live pose to a nearby lattice cell along a gentle arc."""
        x, y, yaw = start
        for h in headings:
            heading = HEADINGS[h][0]
            desired_turn = heading_delta(yaw, heading)
            if abs(desired_turn) > 0.50:
                continue
            mid_angle = yaw + desired_turn / 2
            i, j = self.grid.cell(x + 0.28 * math.cos(mid_angle), y + 0.28 * math.sin(mid_angle))
            for gy in range(max(0, j - 1), min(self.grid.height, j + 2)):
                for gx in range(max(0, i - 1), min(self.grid.width, i + 2)):
                    px, py = self.grid.point(gx, gy)
                    chord = math.hypot(px - x, py - y)
                    if chord < 0.20 or chord > 0.34:
                        continue
                    half = heading_delta(yaw, math.atan2(py - y, px - x))
                    end = yaw + 2 * half
                    if abs(half) > 0.18 or abs(heading_delta(end, heading)) > 0.10:
                        continue
                    length = chord * (half / math.sin(half) if half else 1.0)
                    if self._rolling_alignment_clear(start, end, length):
                        yield (gx, gy, h), length, 2 * half

    def _rotate_mask(self, h, direction):
        key = h, direction
        if key not in self._rotations:
            end = HEADINGS[(h + direction) % len(HEADINGS)][0]
            self._rotations[key] = self._mask(*self._turn_kernels(HEADINGS[h][0], end))
        return self._rotations[key]

    def _spin_body_known(self, start):
        x, y = start[:2]
        radius = self._body.clearance_radius + self.grid.resolution / math.sqrt(2)
        xmin, ymin = self.grid.cell(x - radius, y - radius)
        xmax, ymax = self.grid.cell(x + radius, y + radius)
        for j in range(ymin, ymax + 1):
            for i in range(xmin, xmax + 1):
                px, py = self.grid.point(i, j)
                if math.hypot(px - x, py - y) > radius:
                    continue
                if (not (0 <= i < self.grid.width and 0 <= j < self.grid.height)
                        or self._stopping_occupied[j] & (1 << i)):
                    return False
        return True

    def plan(self, start, goal, *, tolerance=0.08, blocked_departures=(),
             verified_spin=False, frontier_viewpoint=False, deadline=None):
        local_deadline = time.monotonic() + self.budget_s
        deadline = local_deadline if deadline is None else min(local_deadline, deadline)
        if time.monotonic() >= deadline:
            return [], "search_deadline"
        start = tuple(start)
        sx, sy = self.grid.cell(*start[:2])
        gx, gy = self.grid.cell(*goal[:2])
        def inside(x, y):
            return 0 <= x < self.grid.width and 0 <= y < self.grid.height

        if not inside(sx, sy) or not inside(gx, gy):
            return [], "outside_costmap"
        queue, cost, parent, approaches = [], {}, {}, {}
        final = None
        fallback = None
        exact_preference_left = EXACT_PREFERENCE_EXPANSIONS
        goal_yaw = goal[2]

        def estimate(x, y):
            px, py = self.grid.point(x, y)
            return max(0.0, math.hypot(px - goal[0], py - goal[1]) - tolerance)

        live_spin = verified_spin and self._spin_body_known(start)
        departure_goal_distance = math.dist(start[:2], goal[:2])
        bins = sorted(range(len(HEADINGS)), key=lambda h: abs(heading_delta(start[2], HEADINGS[h][0])))
        for h in bins if live_spin else bins[:2]:
            if time.monotonic() >= deadline:
                return [], "search_deadline"
            angle = HEADINGS[h][0]
            # Small alignment errors can be corrected during translation.
            # Check the forward envelope throughout the blend, including the
            # controller's minimum lookahead length.
            delta = abs(heading_delta(start[2], angle))
            aligned = not live_spin and delta < 0.10 and self._rolling_alignment_clear(start, angle)
            if live_spin or aligned or self._turn_clear(sx, sy, start[2], angle):
                key = sx, sy, h
                initial = abs(heading_delta(start[2], angle)) * 0.20
                cost[key] = initial
                heapq.heappush(queue, (initial + 1.25 * estimate(sx, sy), initial, key))
        departure_blocked = any(math.hypot(start[0] - bx, start[1] - by) <= 0.50
                                for bx, by, _ in blocked_departures)
        if not queue and not departure_blocked:
            for key, length, turn in self._rolling_departures(start, bins[:2]):
                cost[key] = length
                approaches[key] = [_arc_pose(start, turn, length, i / 6) for i in range(1, 6)]
                heapq.heappush(queue, (length + 1.25 * estimate(*key[:2]), length, key))
        if time.monotonic() >= deadline:
            return [], "search_deadline"
        while queue and time.monotonic() < deadline:
            _, g, key = heapq.heappop(queue)
            if g != cost[key]:
                continue
            x, y, h = key
            angle, dx, dy = HEADINGS[h]
            px, py = self.grid.point(x, y)
            distance = math.hypot(px - goal[0], py - goal[1])
            if distance <= tolerance and (
                    abs(heading_delta(angle, goal[2])) < 0.10 or self._turn_clear(x, y, angle, goal[2])):
                final = key
                break
            if fallback is not None:
                if exact_preference_left == 0:
                    break
                exact_preference_left -= 1
            # Frontier validation may choose a nearby known-free viewing
            # pose facing the same unexplored area. Normal BT replans keep
            # their original target after the explorer adopts that pose.
            if (frontier_viewpoint and fallback is None and distance <= 0.26
                    and departure_goal_distance - distance >= 0.15
                    and abs(heading_delta(angle, goal[2])) <= 0.65 and key in parent):
                fallback = key
            edges = []
            reused_departure = any(
                math.hypot(px - bx, py - by) <= 0.15 and abs(heading_delta(angle, heading)) < 0.60
                for bx, by, heading in blocked_departures
            )
            if inside(x + dx, y + dy) and not reused_departure and not self._move_mask(h)[y] & (1 << x):
                edges.append(((x + dx, y + dy, h), math.hypot(dx, dy) * self.grid.resolution))
            for direction in (-1, 1):
                if not self._rotate_mask(h, direction)[y] & (1 << x):
                    next_heading = (h + direction) % len(HEADINGS)
                    turn_cost = abs(heading_delta(angle, HEADINGS[next_heading][0])) * 0.20
                    edges.append(((x, y, next_heading), turn_cost))
            for dest, edge_cost in edges:
                path_cost = g + edge_cost
                if path_cost < cost.get(dest, math.inf):
                    cost[dest], parent[dest] = path_cost, key
                    heapq.heappush(queue, (path_cost + 1.25 * estimate(*dest[:2]), path_cost, dest))
        if final is None:
            if fallback is None:
                return [], "search_deadline" if queue else "no_directional_route"
            final = fallback
            goal_yaw = HEADINGS[final[2]][0]
        route = []
        while final in parent:
            route.append(final)
            final = parent[final]
        route.append(final)
        points = [(*self.grid.point(x, y), HEADINGS[h][0]) for x, y, h in reversed(route)]
        if live_spin and final[:2] == (sx, sy):
            points[0] = (*start[:2], points[0][2])
        points = [start, *approaches.get(final, ()), *points]
        return points + [(*points[-1][:2], goal_yaw)], "clear"
