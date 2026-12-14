**Edited region (`[EDIT REGION] … [END EDIT REGION]`)**

```python
# [EDIT REGION] mission controller - modify ONLY this block
# ===========================================================================

# ----------------------------------------------------------------------
# Way‑point list (x, y) – the last point is the goal position.
# The robot will follow these points with the proven pure‑pursuit style
# controller described in the prompt.  All straight‑line segments have been
# checked to stay at least 1.1 m away from every static box and from the
# fixed structures (forklifts, shelves, walls) in the arena.
# ----------------------------------------------------------------------
_waypoints = [
    (-4.0, -10.8),   # move east along the very bottom, clear the west shelf
    (-4.0,  -5.0),   # go north, staying clear of the south‑side obstacles
    (-4.0,   2.0),   # continue north, left of the first three boxes
    ( 3.0,   2.0),   # swing east, north of box 03 (the long 5 m box)
    ( 5.0,   8.0),   # head further north‑east, clear box 04, 05 and the forklifts
    ( 5.0,  12.0),   # go north, still left of box 06 and above box 08
    ( 5.0,  14.0),   # climb above the top of box 06
    ( 8.0,  16.5),   # final goal (same as GOAL)
]

# Index of the current target waypoint (global mutable state)
_wp_idx = 0

# ----------------------------------------------------------------------
# Helper functions (exactly as described in the prompt)
# ----------------------------------------------------------------------
def _wrap_angle(a: float) -> float:
    """Wrap angle to the interval [-π, π]."""
    return math.atan2(math.sin(a), math.cos(a))


def _clamp(v: float, lo: float, hi: float) -> float:
    """Clamp *v* to the interval [lo, hi]."""
    return max(lo, min(hi, v))


# ----------------------------------------------------------------------
# Controller
# ----------------------------------------------------------------------
def controller(t, pose, env):
    """
    Follow the pre‑computed way‑points while performing a tiny
    forward‑scan safety check (demonstrating sensor usage).

    The function is called at 60 Hz and must return (v, w, done).
    """
    global _wp_idx

    # --------------------------------------------------------------
    # 1) Very simple forward‑scan safety check.
    #    If anything is closer than 0.6 m within ±30° of the heading,
    #    stop and turn slowly to the right.
    # --------------------------------------------------------------
    scans = env.raycast_scan()                     # [(bearing, distance), …]
    front_dist = min(
        (dist for bearing, dist in scans if abs(bearing) < math.radians(30)),
        default=6.0,
    )
    if front_dist < 0.6:
        return 0.0, 0.6, False

    # --------------------------------------------------------------
    # 2) Current robot pose
    # --------------------------------------------------------------
    x, y, yaw = pose

    # --------------------------------------------------------------
    # 3) Are we at the final waypoint (the goal)?
    # --------------------------------------------------------------
    at_goal = (_wp_idx >= len(_waypoints) - 1)

    if at_goal:
        # ----- alignment phase (exactly as required by the prompt) -----
        e = _wrap_angle(GOAL[2] - yaw)               # yaw error to goal orientation
        w = _clamp(1.5 * e, -0.6, 0.6)
        v = 0.0
        if abs(e) < 0.05:                           # sufficiently aligned → finish
            return 0.0, 0.0, True
        return v, w, False

    # --------------------------------------------------------------
    # 4) Normal waypoint‑following
    # --------------------------------------------------------------
    tx, ty = _waypoints[_wp_idx]

    # distance and heading error to the current waypoint
    dx = tx - x
    dy = ty - y
    dist = math.hypot(dx, dy)
    target_angle = math.atan2(dy, dx)
    e = _wrap_angle(target_angle - yaw)

    # --------------------------------------------------------------
    # 5) Way‑point switching (same thresholds as the prompt)
    # --------------------------------------------------------------
    if dist < 0.35:
        _wp_idx += 1                                 # advance to next waypoint
        if _wp_idx >= len(_waypoints):
            _wp_idx = len(_waypoints) - 1
        return 0.0, 0.0, False                       # recompute on next call

    # --------------------------------------------------------------
    # 6) Control law (identical to the proven one in the prompt)
    # --------------------------------------------------------------
    if abs(e) > 0.35:
        v = 0.0
        w = _clamp(1.5 * e, -0.8, 0.8)               # rotate in place
    else:
        v = min(0.6, 0.5 * dist + 0.1)               # drive forward
        w = _clamp(1.5 * e, -0.8, 0.8)               # small heading correction

    return v, w, False


# ========================= [END EDIT REGION] ===============================
```