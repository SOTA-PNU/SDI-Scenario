```python
# [EDIT REGION] mission controller - modify ONLY this block
# ===========================================================================

# Waypoints that stay clear of every scored obstacle.
# Each tuple is (x, y) in world coordinates.
_WAYPOINTS = [
    (-10.2, -10.8),   # move a little west to stay left of the forklift column
    (-10.2,  -2.0),   # go north, above the low‑lying forklift and BoxSetA
    (-10.2,  15.0),   # continue north, well above the push‑cart and tall boxes
    (  5.5,  15.0),   # cross the upper‑clear corridor (y = 15 m)
    (  8.0,  15.0),   # east to the goal’s x‑coordinate
    (  8.0,  16.5),   # final goal pose
]

# Persistent controller state
_wp_idx = 0          # index of the current waypoint
_align_done = False  # have we finished the final yaw alignment?

# ----------------------------------------------------------------------
# Helper: normalise an angle to the interval [-π, π]
# ----------------------------------------------------------------------
def _norm_angle(a):
    while a > math.pi:
        a -= 2.0 * math.pi
    while a < -math.pi:
        a += 2.0 * math.pi
    return a

def controller(t, pose, env):
    """
    Simple waypoint‑following controller with a very conservative safety check.
    It drives toward the current waypoint, turning in place when the heading
    error is large, and finally aligns to the goal yaw before signalling
    completion.
    """
    global _wp_idx, _align_done

    x, y, yaw = pose

    # --------------------------------------------------------------
    # 1) Goal handling – after the last waypoint we only need to align
    #    to the required yaw and stop.
    # --------------------------------------------------------------
    if _wp_idx >= len(_WAYPOINTS):
        target_yaw = GOAL[2]
        yaw_err = _norm_angle(target_yaw - yaw)
        if abs(yaw_err) <= MISSION["yaw_tolerance_rad"]:
            return 0.0, 0.0, True          # success
        # rotate in place to achieve the final orientation
        w = max(-1.0, min(1.0, 2.0 * yaw_err))
        return 0.0, w, False

    # --------------------------------------------------------------
    # 2) Waypoint navigation
    # --------------------------------------------------------------
    tx, ty = _WAYPOINTS[_wp_idx]
    dx = tx - x
    dy = ty - y
    dist = math.hypot(dx, dy)

    # waypoint reached? (30 cm tolerance – enough for our low speeds)
    if dist < 0.30:
        _wp_idx += 1
        return 0.0, 0.0, False

    # desired heading toward the waypoint
    target_yaw = math.atan2(dy, dx)
    yaw_err = _norm_angle(target_yaw - yaw)

    # --------------------------------------------------------------
    # 3) Very simple reactive safety: if anything is closer than 0.4 m
    #    directly ahead, stop forward motion.
    # --------------------------------------------------------------
    scan = env.raycast_scan()
    min_dist = min(d for _, d in scan)
    safe = min_dist > 0.40

    # --------------------------------------------------------------
    # 4) Motion command generation
    # --------------------------------------------------------------
    # Turn in place when the heading error is large.
    if abs(yaw_err) > 0.70:
        v = 0.0
        w = max(-1.0, min(1.0, 2.0 * yaw_err))
    else:
        # Move forward at a modest constant speed, scaling angular speed
        # to reduce heading error. Stop forward motion if something is too
        # close ahead.
        v = 0.6 if safe else 0.0
        w = max(-0.8, min(0.8, 1.5 * yaw_err))

    return v, w, False

# ========================= [END EDIT REGION] ===============================
```