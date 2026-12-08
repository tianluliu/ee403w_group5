"""Conservative local-grid check for the modified translating trajectory."""

import math


def governed_sweep_clear(grid, pose, twist, profile, horizon_s=2.0):
    """Check sampled padded footprint along the arc and its bounded stop.

    Pose is in grid coordinates in metres. Unknown, lethal and out-of-grid
    cells are blocked. Inflation retains its separate planning cost.
    """
    resolution, width, height, cells = grid
    x, y, yaw = pose
    arc = abs(twist.linear) * horizon_s
    turn = twist.angular * horizon_s
    sign = math.copysign(1, twist.linear)
    envelope = profile.envelope
    stopping = profile.forward_stop_m if sign > 0 else profile.reverse_stop_m
    stop_yaw = max(profile.left_stop_rad, profile.right_stop_rad)
    step = resolution / 2
    count = max(1, math.ceil((arc + abs(turn) * envelope.clearance_radius) / step))
    pad = resolution / math.sqrt(2) + step / 2

    def clear(cx, cy, angle, extra=0.0):
        c, s = math.cos(angle), math.sin(angle)
        radius = envelope.clearance_radius + pad + extra
        for j in range(math.floor((cy - radius) / resolution), math.ceil((cy + radius) / resolution)):
            dy = (j + 0.5) * resolution - cy
            for i in range(math.floor((cx - radius) / resolution), math.ceil((cx + radius) / resolution)):
                dx = (i + 0.5) * resolution - cx
                if (envelope.contains(c * dx + s * dy, -s * dx + c * dy, extra=pad + extra)
                        and (not (0 <= i < width and 0 <= j < height)
                             or cells[j * width + i] < 0 or cells[j * width + i] >= 100)):
                    return False
        return True

    for i in range(count + 1):
        fraction = i / count
        theta = turn * fraction
        distance = arc * fraction * sign
        half = theta / 2
        travel = distance * (math.sin(half) / half if half else 1.0)
        cx = x + travel * math.cos(yaw + half)
        cy = y + travel * math.sin(yaw + half)
        if not clear(cx, cy, yaw + theta):
            return False

    # The signed stopping yaw can differ from the arc because the wheels
    # brake unevenly. Bound the axle displacement in any direction.
    stop_steps = max(1, math.ceil(stop_yaw * envelope.clearance_radius / step))
    return all(clear(cx, cy, yaw + turn + stop_yaw * i / stop_steps, stopping)
               for i in range(-stop_steps, stop_steps + 1))
