```python
# [EDIT REGION] mission controller - modify ONLY this block
# ===========================================================================

# Waypoints designed to avoid all known obstacles:
#   1. Move north a bit, then east to clear the left‑most boxes.
#   2. Go further east to stay clear of the forklift (x≈5.3) and the tall box cluster.
#   3. Move north above the tall boxes (y>14.5) and finally head to the goal.
# Waypoint format: (x, y)
_WAYPOINTS = [
    (-9.0, -8.0),      # clear the start‑area rack
    (-9.0, -5.5),      # north, still left of box 00
    (-5.5, -5.5),      # east, clear box 00 and box 09
    (-5.5, 14.5),      # north, well above box 06 and other tall objects
    (8.0, 14.5),       # east across the open upper part of the arena
    (8.0, 16.5),       # goal position
]

# controller state
_wp_idx = 0          # current waypoint index
_align_done = False  # have we finished the final yaw alignment?

# helper: angle normalisation to [-π, π]
def _norm_angle(a):
    while a > math.pi:
        a -= 2 * math.pi
    while a < -math.pi:
        a += 2 * math.pi
    return a

def controller(t, pose, env):
    """
    Simple waypoint‑following controller with a very conservative safety check.
    It drives straight toward the current waypoint, turning in place when the
    heading error is large, and stops when the final pose is reached within the
    required tolerances.
    """
    global _wp_idx, _align_done

    x, y, yaw = pose

    # ----------------------------------------------------------------------
    # 1)  Goal handling – when the last waypoint is reached we only need to
    #     align to the required yaw and stop.
    # ----------------------------------------------------------------------
    if _wp_idx >= len(_WAYPOINTS):
        # final alignment
        target_yaw = GOAL[2]
        yaw_err = _norm_angle(target_yaw - yaw)
        if abs(yaw_err) < MISSION["yaw_tolerance_rad"]:
            # success – stop the robot
            return 0.0, 0.0, True
        # rotate in place
        w = max(-1.0, min(1.0, 2.0 * yaw_err))
        return 0.0, w, False

    # ----------------------------------------------------------------------
    # 2)  Waypoint navigation
    # ----------------------------------------------------------------------
    tx, ty = _WAYPOINTS[_wp_idx]
    dx = tx - x
    dy = ty - y
    dist = math.hypot(dx, dy)

    # reached the current waypoint?
    if dist < 0.3:          # 30 cm tolerance – enough for our slow motion
        _wp_idx += 1
        return 0.0, 0.0, False

    # desired heading toward the waypoint
    target_yaw = math.atan2(dy, dx)
    yaw_err = _norm_angle(target_yaw - yaw)

    # ----------------------------------------------------------------------
    # 3)  Very simple reactive safety: if something is closer than 0.4 m
    #     directly ahead, stop forward motion.
    # ----------------------------------------------------------------------
    scan = env.raycast_scan()
    min_dist = min(d for _, d in scan)
    safe = min_dist > 0.4

    # ----------------------------------------------------------------------
    # 4)  Motion command generation
    # ----------------------------------------------------------------------
    # turn in place when the heading error is large
    if abs(yaw_err) > 0.2:
        w = max(-1.0, min(1.0, 2.0 * yaw_err))
        v = 0.0
    else:
        # go forward, but scale speed down when we are not well aligned
        speed = 0.5 * (1.0 - min(1.0, abs(yaw_err) / 0.2))
        v = speed if safe else 0.0
        w = max(-0.5, min(0.5, yaw_err))

    return v, w, False

# ========================= [END EDIT REGION] ===============================
```