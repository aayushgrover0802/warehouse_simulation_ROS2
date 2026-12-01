"""Small controllers shared by the explorer and the mission manager. Pure Python.

Kept free of ROS so they can be tested against the simulator directly.
"""
import math


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


def staging_pose(st, back=0.5):
    """Pose `back` metres behind a docking pose, same heading (where Nav2 goes)."""
    return (st['x'] - back * math.cos(st['yaw']), st['y'] - back * math.sin(st['yaw']), st['yaw'])


def go_to_point(pose, goal, front, v_max=0.35, w_max=1.0, tol=0.25, stop_dist=0.45):
    """Simple turn-then-drive controller for the mapping tour.

    pose (x, y, yaw), goal (x, y), front = lidar range straight ahead.
    Returns (v, w, reached).
    """
    dx, dy = goal[0] - pose[0], goal[1] - pose[1]
    dist = math.hypot(dx, dy)
    if dist < tol:
        return 0.0, 0.0, True
    err = wrap(math.atan2(dy, dx) - pose[2])
    w = max(-w_max, min(w_max, 1.8 * err))
    if abs(err) > 0.5:
        return 0.0, w, False                 # turn on the spot first
    v = min(v_max, 0.6 * dist) * (1.0 - abs(err) / 0.5 * 0.6)
    if front < stop_dist:
        v = 0.0                              # something in the way: just turn
    return v, w, False


def turn_to(yaw, target, w_max=0.8, tol=0.05):
    err = wrap(target - yaw)
    if abs(err) < tol:
        return 0.0, True
    return max(-w_max, min(w_max, 2.0 * err)), False


def dock_step(front, left, right, dock_dist=0.40, v=0.08, k_align=1.5):
    """Creep straight at a counter/shelf until the lidar says we are close.

    front: min range straight ahead; left/right: ranges at +-10 deg.
    Aligns square to the face using left-right symmetry.
    Returns (v, w, done).
    """
    if front <= dock_dist:
        return 0.0, 0.0, True
    w = 0.0
    if math.isfinite(left) and math.isfinite(right) and abs(left - right) < 0.3:
        w = max(-0.3, min(0.3, -k_align * (left - right)))
    speed = v if front > dock_dist + 0.15 else 0.5 * v
    return speed, w, False


def ranges_at(scan_ranges, angle_min, angle_inc, deg_list, half_window_deg=2.0):
    """Min range in a small window around each angle (degrees, 0 = forward)."""
    n = len(scan_ranges)
    out = []
    for d in deg_list:
        lo = int(round((math.radians(d - half_window_deg) - angle_min) / angle_inc))
        hi = int(round((math.radians(d + half_window_deg) - angle_min) / angle_inc))
        vals = [scan_ranges[i % n] for i in range(lo, hi + 1)]
        vals = [r for r in vals if r == r]   # drop NaN
        out.append(min(vals) if vals else float('inf'))
    return out


# Mapping tour through the aisles, in the map frame (= world frame at spawn).
EXPLORE_ROUTE = [
    (1.5, -2.2), (2.5, -3.4), (4.5, -2.3), (7.5, -2.3), (9.5, -2.4),
    (10.6, -1.3), (9.6, 0.4), (9.6, 2.6), (8.5, 4.3), (6.0, 4.3), (3.5, 4.0),
    (2.5, 3.0), (2.0, 0.8), (7.5, 0.75), (0.3, 0.0),
]
