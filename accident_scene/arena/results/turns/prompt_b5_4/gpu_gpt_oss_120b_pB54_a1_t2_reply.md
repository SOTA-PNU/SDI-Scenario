```python
# Waypoints that stay well above the rackshield and moving objects.
# Path: north to y=5, east to x=5, north to y=14, east to goal.
WAYPOINTS = [
    (-9.0, 5.0),    # north, clear of rackshield and box 00
    (5.0, 5.0),     # east across the middle of the arena
    (5.0, 14.0),    # north towards the upper area
    (8.0, 14.0),    # east to line up with the goal
    (GOAL[0], GOAL[1]),
]

_wp_idx = 0


def _wrap_angle(a):
    """Wrap angle to [-pi, pi]."""
    return math.atan2(math.sin(a), math.cos(a))


def controller(t, pose, env):
    """Waypoint controller with simple repulsion after the first waypoint."""
    import math, numpy as np

    global _wp_idx
    x, y, yaw = pose
    tx, ty = WAYPOINTS[_wp_idx]

    # Vector to current waypoint
    dx = tx - x
    dy = ty - y
    dist = math.hypot(dx, dy)

    # Advance to next waypoint when close enough
    if dist < 0.35 and _wp_idx < len(WAYPOINTS) - 1:
        _wp_idx += 1
        tx, ty = WAYPOINTS[_wp_idx]
        dx = tx - x
        dy = ty - y
        dist = math.hypot(dx, dy)

    # -----------------------------------------------------------------
    # Sensor processing
    front = lidar2d_points("front")
    back = lidar2d_points("back")
    if front.size == 0 and back.size == 0:
        dyn_pts = np.zeros((0, 2))
    else:
        pts = np.vstack([front, back])
        pts_world = to_world(pts, pose)
        # Points that are not part of the static map (moving obstacles)
        dyn_pts = unmapped_points(pts_world, margin=0.15)

    # Repulsive vector from dynamic obstacles (only after first waypoint)
    rep = np.array([0.0, 0.0])
    if _wp_idx > 0 and dyn_pts.shape[0] > 0:
        safety = 1.0  # safety radius [m]
        vec = np.stack([x - dyn_pts[:, 0], y - dyn_pts[:, 1]], axis=1)
        d = np.linalg.norm(vec, axis=1)
        mask = d < safety
        if mask.any():
            vec = vec[mask]
            d = d[mask]
            w = (safety - d) / safety
            rep = (vec * w[:, None]).sum(axis=0)

    # -----------------------------------------------------------------
    # Combine goal direction and repulsion
    goal_dir = np.array([dx, dy])
    if np.linalg.norm(goal_dir) > 1e-6:
        goal_dir = goal_dir / np.linalg.norm(goal_dir)

    if np.linalg.norm(rep) > 0:
        rep_dir = rep / np.linalg.norm(rep)
        blend = 0.4
        desired = (1 - blend) * goal_dir + blend * rep_dir
    else:
        desired = goal_dir

    target_yaw = math.atan2(desired[1], desired[0])
    e = _wrap_angle(target_yaw - yaw)

    # -----------------------------------------------------------------
    # Motion command: rotate in place if needed, otherwise move forward
    if abs(e) > 0.2:
        v = 0.1
        w = max(-0.8, min(0.8, 1.5 * e))
    else:
        # Forward speed (max 0.6 m/s) with a small offset for smoother start
        v = min(0.6, 0.5 * dist + 0.1)
        w = max(-0.8, min(0.8, 1.5 * e))

    # -----------------------------------------------------------------
    # Final alignment at the goal
    if _wp_idx == len(WAYPOINTS) - 1 and dist < 0.25:
        e_align = _wrap_angle(GOAL[2] - yaw)
        if abs(e_align) < 0.05:
            return 0.0, 0.0, True
        v = 0.0
        w = max(-0.6, min(0.6, 1.5 * e_align))

    # Debug output (optional, does not affect scoring)
    print("DBG", {
        "t": t,
        "wp_idx": _wp_idx,
        "target": (tx, ty),
        "dist": round(dist, 2),
        "e": round(e, 3),
        "v": round(v, 2),
        "w": round(w, 3),
        "dyn": int(dyn_pts.shape[0])
    })

    return v, w, False
```