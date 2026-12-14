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
# The robot follows a small set of way‑points that stay clear of every
# static box defined in MISSION and also avoid the forklift that appears in
# the arena.  After the last waypoint the robot aligns its yaw with the goal.
_WAYPOINTS = [
    (-9.0, -5.0),   # 1 – move north a little, clear the low‑row boxes
    (-9.0, 14.0),   # 2 – go straight north along the western wall,
                    #     well above all boxes (the highest box centre is y≈13.4)
    ( 9.0, 14.0),   # 3 – cross the arena eastward, still above every obstacle
    ( 8.0, 16.5),   # 4 – final goal position (same XY as GOAL)
]

# Simple proportional controller parameters
_KP_ANGLE = 2.0          # gain for heading error
_KP_DIST  = 0.6          # gain for distance (speed scaling)
_MAX_SPEED = 0.6         # [m/s] – safe, modest speed
_MAX_ANG   = 1.0         # [rad/s] – maximum yaw rate
_WP_TOL    = 0.35        # [m] – distance at which a waypoint is considered reached
_OBS_DIST  = 0.9         # [m] – start braking if an obstacle is this close
_OBS_ANGLE = 0.5         # [rad] – consider only beams roughly in front

# Persistent state between calls
_current_wp = 0          # index of the waypoint currently pursued
_done = False            # becomes True once the goal pose is satisfied


def _normalize_angle(a: float) -> float:
    """Wrap angle to the interval [-π, π]."""
    while a > math.pi:
        a -= 2.0 * math.pi
    while a < -math.pi:
        a += 2.0 * math.pi
    return a


def controller(t, pose, env):
    """
    Waypoint‑following controller.

    Returns (v, w, done) where:
        v – forward speed [m/s]
        w – yaw rate   [rad/s]
        done – True when the robot has reached GOAL with correct yaw.
    """
    global _current_wp, _done

    # ------------------------------------------------------------------
    #  Goal‑alignment phase (after the last waypoint has been reached)
    # ------------------------------------------------------------------
    if _done:
        # Already finished – keep the robot stopped.
        return 0.0, 0.0, True

    # ------------------------------------------------------------------
    #  If we have visited every waypoint, only yaw alignment remains.
    # ------------------------------------------------------------------
    if _current_wp >= len(_WAYPOINTS):
        # Desired yaw from the mission definition
        _, _, goal_yaw = GOAL
        _, _, cur_yaw = pose
        yaw_err = _normalize_angle(goal_yaw - cur_yaw)

        # Simple proportional yaw controller
        w = max(-_MAX_ANG, min(_MAX_ANG, _KP_ANGLE * yaw_err))
        v = 0.0

        # Check position & yaw tolerances
        goal_x, goal_y, _ = GOAL
        dx = pose[0] - goal_x
        dy = pose[1] - goal_y
        pos_err = math.hypot(dx, dy)

        if (pos_err <= MISSION["position_tolerance_m"] and
                abs(yaw_err) <= MISSION["yaw_tolerance_rad"]):
            _done = True
            return 0.0, 0.0, True
        else:
            return v, w, False

    # ------------------------------------------------------------------
    #  Normal waypoint navigation
    # ------------------------------------------------------------------
    wp_x, wp_y = _WAYPOINTS[_current_wp]

    # Vector from robot to the current waypoint
    dx = wp_x - pose[0]
    dy = wp_y - pose[1]
    dist = math.hypot(dx, dy)

    # Desired heading and heading error
    target_yaw = math.atan2(dy, dx)
    yaw_err = _normalize_angle(target_yaw - pose[2])

    # Proportional steering
    w = max(-_MAX_ANG, min(_MAX_ANG, _KP_ANGLE * yaw_err))

    # Speed scales down when a large turn is required or we are close
    turn_factor = max(0.0, 1.0 - min(1.0, abs(yaw_err) / (math.pi / 2)))
    v = _MAX_SPEED * turn_factor * (dist / (dist + 0.5))

    # ------------------------------------------------------------------
    #  Reactive obstacle avoidance (brake / turn away)
    # ------------------------------------------------------------------
    scans = env.raycast_scan()
    for bearing, distance in scans:
        if distance < _OBS_DIST and abs(bearing) < _OBS_ANGLE:
            # Obstacle directly ahead – stop forward motion and turn away.
            v = 0.0
            turn_dir = -1.0 if bearing > 0 else 1.0
            w = turn_dir * _MAX_ANG
            break

    # ------------------------------------------------------------------
    #  Waypoint arrival test
    # ------------------------------------------------------------------
    if dist <= _WP_TOL:
        # Snap to the waypoint to avoid drift and advance.
        _current_wp += 1
        v = 0.0
        w = 0.0

    return v, w, False


# ========================= [END EDIT REGION] ===============================

```