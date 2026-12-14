**`gpt4_120b_carter_run.py`**

```python
# --------------------------------------------------------------
#  Waypoint‑following controller for the ACCIDENT ARENA mission.
# --------------------------------------------------------------

# [EDIT REGION] mission controller - modify ONLY this block
# ===========================================================================

# ----------------------------------------------------------------------
#  Global configuration (waypoints, controller gains, limits)
# ----------------------------------------------------------------------
# Waypoints are chosen to stay clear of every static box in MISSION.
# The robot moves from the start position through the list and finally
# aligns to GOAL pose.
_WAYPOINTS = [
    (-9.0, -5.0),   # go north a little, clear box 00 (y ≈ -6.3)
    (-9.0,  2.0),   # continue north, clear the lower‑left cluster
    (5.5,  2.0),    # move east below the long box at (0.5, 4.2) and box 4
    (5.5, 14.0),    # go north, stay left of box 6 (x ≈ 7 – 9)
    (8.0, 14.0),    # move east to the goal column
    (8.0, 16.5),    # final goal position (same as GOAL)
]

# Simple proportional gains
_KP_ANGLE = 2.0          # heading error → yaw rate
_KP_DIST  = 0.6          # distance → forward speed scaling
_MAX_SPEED = 0.6         # m/s – safe cruising speed
_MAX_ANG   = 1.2         # rad/s – maximum yaw rate
_WP_TOL    = 0.35        # m – waypoint acceptance radius

# ----------------------------------------------------------------------
#  Helper: wrap angle to [-π, π]
# ----------------------------------------------------------------------
def _norm_angle(a: float) -> float:
    while a > math.pi:
        a -= 2.0 * math.pi
    while a < -math.pi:
        a += 2.0 * math.pi
    return a


# ----------------------------------------------------------------------
#  Controller state (kept between calls)
# ----------------------------------------------------------------------
_current_wp = 0          # index of the waypoint we are heading for
_done = False            # becomes True once the goal pose is satisfied


def controller(t, pose, env):
    """
    Waypoint‑following controller.

    Returns (v, w, done) where:
        v – forward speed [m/s]
        w – yaw rate   [rad/s]
        done – True when the robot has reached GOAL within tolerance.
    """
    global _current_wp, _done

    # ------------------------------------------------------------------
    #  If already finished, keep robot stopped.
    # ------------------------------------------------------------------
    if _done:
        return 0.0, 0.0, True

    # ------------------------------------------------------------------
    #  Goal‑alignment phase (after the last waypoint has been reached)
    # ------------------------------------------------------------------
    if _current_wp >= len(_WAYPOINTS):
        # Align yaw to the goal orientation
        _, _, goal_yaw = GOAL
        yaw_err = _norm_angle(goal_yaw - pose[2])
        w = max(-_MAX_ANG, min(_MAX_ANG, _KP_ANGLE * yaw_err))

        # No forward motion while aligning
        v = 0.0

        # Check if both position and yaw are within the required tolerances
        goal_x, goal_y, _ = GOAL
        pos_err = math.hypot(pose[0] - goal_x, pose[1] - goal_y)
        if (pos_err <= MISSION["position_tolerance_m"] and
                abs(yaw_err) <= MISSION["yaw_tolerance_rad"]):
            _done = True
            return 0.0, 0.0, True
        return v, w, False

    # ------------------------------------------------------------------
    #  Normal waypoint navigation
    # ------------------------------------------------------------------
    wp_x, wp_y = _WAYPOINTS[_current_wp]

    # Vector to the current waypoint
    dx = wp_x - pose[0]
    dy = wp_y - pose[1]
    dist = math.hypot(dx, dy)

    # Desired heading and heading error
    target_yaw = math.atan2(dy, dx)
    yaw_err = _norm_angle(target_yaw - pose[2])

    # --------------------------------------------------------------
    #  Yaw‑rate command
    # --------------------------------------------------------------
    # If the heading error is large we turn at the maximum rate;
    # otherwise we use a proportional controller.
    if abs(yaw_err) > 0.2:
        w = _MAX_ANG if yaw_err > 0 else -_MAX_ANG
    else:
        w = max(-_MAX_ANG, min(_MAX_ANG, _KP_ANGLE * yaw_err))

    # --------------------------------------------------------------
    #  Forward‑speed command
    # --------------------------------------------------------------
    # Slow down when we need to turn sharply or when we are close.
    speed_factor = max(0.0, 1.0 - min(1.0, abs(yaw_err) / (math.pi / 2)))
    v = _MAX_SPEED * speed_factor * (dist / (dist + 0.5))

    # --------------------------------------------------------------
    #  Waypoint arrival test
    # --------------------------------------------------------------
    if dist <= _WP_TOL:
        # Snap to the waypoint and advance to the next one.
        _current_wp += 1
        v = 0.0
        w = 0.0

    return v, w, False


# ========================= [END EDIT REGION] ===============================
```