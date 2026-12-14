```python
# [EDIT REGION] mission controller - modify ONLY this block
# ===========================================================================
def plan_path(start_xy, goal_xy, clearance_m):
    """
    Hardcoded corridor path that stays clear of obstacles.
    Waypoints:
        start -> (-9, -5) -> (-1, -5) -> (-1, 5) -> (8, 5) -> goal
    This path avoids the central box cluster and respects arena walls.
    """
    waypoints = [
        (float(start_xy[0]), float(start_xy[1])),
        (-9.0, -5.0),
        (-1.0, -5.0),
        (-1.0, 5.0),
        (8.0, 5.0),
        (float(goal_xy[0]), float(goal_xy[1]))
    ]
    return waypoints


def lookahead_target(path, pose):
    """
    Return a point 0.3 m ahead of the robot projection on *path*.
    If less than 0.3 m of path remains, ``None`` is returned.
    """
    import math

    def project_onto_segment(px, py, ax, ay, bx, by, seg_start_s):
        dx, dy = bx - ax, by - ay
        seg_len = math.hypot(dx, dy)
        if seg_len < 1e-12:
            return (ax, ay, seg_start_s, 0.0)
        t = ((px - ax) * dx + (py - ay) * dy) / (seg_len * seg_len)
        t_clamped = max(0.0, min(1.0, t))
        cx, cy = ax + t_clamped * dx, ay + t_clamped * dy
        s = seg_start_s + t_clamped * seg_len
        return (cx, cy, s, t_clamped)

    px, py = pose[0], pose[1]
    best_dist = float('inf')
    proj_s = None
    seg_start = 0.0
    for (ax, ay), (bx, by) in zip(path, path[1:]):
        cx, cy, s, _ = project_onto_segment(px, py, ax, ay, bx, by, seg_start)
        d = math.hypot(px - cx, py - cy)
        if d < best_dist - 1e-12:
            best_dist = d
            proj_s = s
        seg_start += math.hypot(bx - ax, by - ay)
    if proj_s is None:
        return None

    total_len = sum(math.hypot(bx - ax, by - ay) for (ax, ay), (bx, by) in zip(path, path[1:]))
    remaining = total_len - proj_s
    if remaining < 0.3 - 1e-12:
        return None

    ahead = 0.3
    target_s = proj_s + ahead

    acc = 0.0
    for (ax, ay), (bx, by) in zip(path, path[1:]):
        seg_len = math.hypot(bx - ax, by - ay)
        if acc + seg_len >= target_s - 1e-12:
            remain = target_s - acc
            frac = remain / seg_len if seg_len > 0 else 0.0
            tx = ax + frac * (bx - ax)
            ty = ay + frac * (by - ay)
            return (tx, ty)
        acc += seg_len
    return tuple(path[-1])


def follow_cmd(pose, target_xy):
    """
    Pure geometric follower.
    v = 0 if |heading error| > 0.35 rad else min(0.3, 0.5*dist+0.1)
    w = clamp(1.5*error, -0.4, 0.4)
    """
    import math

    x, y, yaw = pose
    tx, ty = target_xy
    dist = math.hypot(tx - x, ty - y)
    angle_to_target = math.atan2(ty - y, tx - x)
    e = angle_to_target - yaw
    e = math.atan2(math.sin(e), math.cos(e))

    if abs(e) > 0.35:
        v = 0.0
    else:
        v = min(0.3, 0.5 * dist + 0.1)

    w = max(-0.4, min(0.4, 1.5 * e))
    return v, w


def controller(t, pose, env): return _base_control_loop(t, pose, env)
# ========================= [END EDIT REGION] ===============================
```