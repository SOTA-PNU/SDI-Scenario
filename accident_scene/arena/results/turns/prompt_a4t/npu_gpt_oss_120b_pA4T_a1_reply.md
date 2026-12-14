```python
# [EDIT REGION] mission controller - modify ONLY this block
# ===========================================================================

def _wrap_angle(a):
    """Wrap angle to [-π, π]."""
    return math.atan2(math.sin(a), math.cos(a))


def _clamp(v, lo, hi):
    """Clamp v to the interval [lo, hi]."""
    return max(lo, min(hi, v))


# Way‑points that keep a safe clearance (>1.1 m) from all boxes and fixed
# structures while using fewer intermediate points than the original solution.
# The last point is the goal (GOAL) itself.
_WAYPOINTS = [
    (-5.0, -10.8),   # start – move east away from the left wall
    (-5.0, 5.8),     # go north, still clear of the left‑side shelf
    (-5.0, 9.0),     # go higher to pass above box 09
    (0.0, 10.0),     # shift east before the cluster around (‑2, 11)
    (1.5, 12.0),     # clear the central obstacle field
    (1.5, 16.5),     # go north past the remaining boxes
    (GOAL[0], GOAL[1])  # final goal position
]

# Tuned control gains – higher than the original but still safe.
_MAX_SPEED = 1.5          # m/s (well below the 2 m/s hardware limit)
_MAX_ANG_SPEED = 1.5      # rad/s (below the 3 rad/s hardware limit)
_KP_ANG = 2.0             # angular gain
_KP_DIST = 0.8            # distance gain for forward speed
_E_THRESH_ROT = 0.35      # rad – rotate‑in‑place threshold
_DIST_THRESH_WP = 0.45    # m – waypoint switch threshold


def controller(t, pose, env):
    """Follow the reduced waypoint list with a faster, still safe controller."""
    # initialise static state on first call
    if not hasattr(controller, "idx"):
        controller.idx = 0          # current waypoint index
        controller.align = False    # flag for goal‑alignment phase

    x, y, yaw = pose

    # ------------------------------------------------------------------
    # 1️⃣ Goal‑alignment phase (after the last waypoint)
    # ------------------------------------------------------------------
    if controller.align:
        e = _wrap_angle(GOAL[2] - yaw)
        w = _clamp(_KP_ANG * e, -_MAX_ANG_SPEED, _MAX_ANG_SPEED)
        if abs(e) < 0.05:
            # finished – report success
            return 0.0, 0.0, True
        return 0.0, w, False

    # ------------------------------------------------------------------
    # 2️⃣ Normal waypoint‑following
    # ------------------------------------------------------------------
    tx, ty = _WAYPOINTS[controller.idx]

    # distance and heading error to the current waypoint
    dx = tx - x
    dy = ty - y
    dist = math.hypot(dx, dy)
    e = _wrap_angle(math.atan2(dy, dx) - yaw)

    # advance to the next waypoint if we are close enough (except for the goal)
    if controller.idx < len(_WAYPOINTS) - 1 and dist < _DIST_THRESH_WP:
        controller.idx += 1
        tx, ty = _WAYPOINTS[controller.idx]
        dx = tx - x
        dy = ty - y
        dist = math.hypot(dx, dy)
        e = _wrap_angle(math.atan2(dy, dx) - yaw)

    # ------------------------------------------------------------------
    # 3️⃣ Control law (faster than the original, still respecting limits)
    # ------------------------------------------------------------------
    if abs(e) > _E_THRESH_ROT:
        # rotate on the spot
        v = 0.0
        w = _clamp(_KP_ANG * e, -_MAX_ANG_SPEED, _MAX_ANG_SPEED)
    else:
        # move forward while correcting heading
        v = min(_MAX_SPEED, _KP_DIST * dist + 0.2)
        w = _clamp(_KP_ANG * e, -_MAX_ANG_SPEED, _MAX_ANG_SPEED)

    # when the last waypoint (the goal) is reached, switch to alignment mode
    if controller.idx == len(_WAYPOINTS) - 1 and dist < 0.25:
        controller.align = True

    return v, w, False


# ========================= [END EDIT REGION] ===============================
```