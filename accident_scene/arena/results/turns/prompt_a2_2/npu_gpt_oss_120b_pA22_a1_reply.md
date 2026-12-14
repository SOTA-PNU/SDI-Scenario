```python
# [EDIT REGION] mission controller - modify ONLY this block
# ===========================================================================

# Waypoints that safely avoid all scored obstacles.
# The robot follows them in order, then aligns to the GOAL yaw and stops.
# The final waypoint is the GOAL position.
WAYPOINTS = [
    (-4.5, -10.8),   # east along the southern wall
    (-4.5, 6.0),     # north, clear of the left‑hand pillar and rack
    (5.5, 6.0),      # east, staying south of the central box cluster
    (5.5, 15.5),     # north, passing above arena_box_06
    (8.0, 15.5),     # east toward the goal column
    (8.0, 16.5),     # GOAL position
]

# Persistent index of the current waypoint.
wp_idx = 0


def _angle_diff(a, b):
    """Shortest signed angular difference from b to a (radians)."""
    d = a - b
    while d > math.pi:
        d -= 2.0 * math.pi
    while d < -math.pi:
        d += 2.0 * math.pi
    return d


def controller(t, pose, env):
    """
    Simple pure‑pursuit controller with a tiny obstacle‑avoidance safeguard.

    Returns (v, w, done):
      v – forward speed (m/s)
      w – yaw rate (rad/s)
      done – True when the robot has reached the goal and is correctly aligned.
    """
    global wp_idx

    x, y, yaw = pose

    # ------------------------------------------------------------------
    # 1) Goal handling – after the last waypoint has been reached.
    # ------------------------------------------------------------------
    if wp_idx >= len(WAYPOINTS):
        # Align to the goal yaw.
        yaw_err = _angle_diff(GOAL[2], yaw)
        if abs(yaw_err) <= MISSION["yaw_tolerance_rad"]:
            return 0.0, 0.0, True      # success
        w = max(-1.0, min(1.0, 2.0 * yaw_err))
        return 0.0, w, False

    # ------------------------------------------------------------------
    # 2) Waypoint navigation.
    # ------------------------------------------------------------------
    tx, ty = WAYPOINTS[wp_idx]
    dx = tx - x
    dy = ty - y
    dist = math.hypot(dx, dy)

    # Advance to the next waypoint when we are close enough.
    if dist < 0.2:
        wp_idx += 1
        return controller(t, pose, env)

    # Desired heading toward the current waypoint.
    desired_yaw = math.atan2(dy, dx)
    yaw_err = _angle_diff(desired_yaw, yaw)

    # ------------------------------------------------------------------
    # 3) Minimal obstacle‑avoidance safeguard.
    #    Stop forward motion only if something is closer than 0.2 m.
    # ------------------------------------------------------------------
    scans = env.raycast_scan()
    min_dist = min(d for _, d in scans)
    stop_for_obstacle = min_dist < 0.2

    # ------------------------------------------------------------------
    # 4) Command generation.
    # ------------------------------------------------------------------
    # Forward speed – slower when a sharp turn is required.
    v = 0.4 if abs(yaw_err) < 0.5 else 0.2
    if stop_for_obstacle:
        v = 0.0

    # Yaw rate – proportional controller, limited to ±1 rad/s.
    w = max(-1.0, min(1.0, 2.0 * yaw_err))

    return v, w, False


# ========================= [END EDIT REGION] ===============================
```