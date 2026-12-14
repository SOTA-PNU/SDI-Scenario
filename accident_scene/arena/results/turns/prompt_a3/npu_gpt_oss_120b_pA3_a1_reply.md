```python
# [EDIT REGION] mission controller - modify ONLY this block
# ===========================================================================

# Waypoints (including the final GOAL position)
_WAYPOINTS = [(-4.7, -7.3), (-3.7, 5.1), (0.7, 11.3), (2.3, 15.1), (8.0, 16.5)]

def _wrap_angle(a):
    """Wrap angle to [-π, π]."""
    return math.atan2(math.sin(a), math.cos(a))

def _clamp(v, lo, hi):
    """Clamp v into [lo, hi]."""
    return max(lo, min(hi, v))

def controller(t, pose, env):
    """
    Waypoint‑following controller.

    The robot moves from START through the fixed list of waypoints
    and finally aligns to the GOAL yaw.
    """
    # Initialise persistent state on first call
    if not hasattr(controller, "wp_idx"):
        controller.wp_idx = 0          # index of current waypoint in _WAYPOINTS
        controller.align = False      # True when we are in the final yaw‑alignment stage

    x, y, yaw = pose

    # ----------------------------------------------------------------------
    # 1.  Goal handling (last waypoint)
    # ----------------------------------------------------------------------
    if controller.wp_idx >= len(_WAYPOINTS) - 1:      # we are at the final waypoint (GOAL)
        # Distance to the final point
        tx, ty = _WAYPOINTS[-1]
        dx, dy = tx - x, ty - y
        dist = math.hypot(dx, dy)

        # Once we are close enough, switch to pure yaw‑alignment
        if not controller.align and dist < 0.25:
            controller.align = True

        if controller.align:
            # Align to the goal yaw
            e = _wrap_angle(GOAL[2] - yaw)
            w = _clamp(1.5 * e, -0.6, 0.6)
            v = 0.0
            if abs(e) < 0.05:
                # Goal reached and correctly oriented
                return 0.0, 0.0, True
            return v, w, False

        # Not yet close enough to start alignment – treat as a normal waypoint
        # (use the same logic as for intermediate waypoints)
    else:
        # Normal intermediate waypoint
        tx, ty = _WAYPOINTS[controller.wp_idx]

    # ----------------------------------------------------------------------
    # 2.  Waypoint navigation
    # ----------------------------------------------------------------------
    # Compute distance and heading error to the current target
    dx, dy = tx - x, ty - y
    dist = math.hypot(dx, dy)
    e = _wrap_angle(math.atan2(dy, dx) - yaw)

    # Advance to next waypoint if we are sufficiently close (except for the final one)
    while controller.wp_idx < len(_WAYPOINTS) - 1 and dist < 0.35:
        controller.wp_idx += 1
        tx, ty = _WAYPOINTS[controller.wp_idx]
        dx, dy = tx - x, ty - y
        dist = math.hypot(dx, dy)
        e = _wrap_angle(math.atan2(dy, dx) - yaw)

    # ----------------------------------------------------------------------
    # 3.  Command generation
    # ----------------------------------------------------------------------
    if abs(e) > 0.35:
        # Large heading error → rotate in place
        v = 0.0
        w = _clamp(1.5 * e, -0.8, 0.8)
    else:
        # Small heading error → move forward while correcting yaw
        v = min(0.6, 0.5 * dist + 0.1)
        w = _clamp(1.5 * e, -0.8, 0.8)

    return v, w, False

# ========================= [END EDIT REGION] ===============================
```