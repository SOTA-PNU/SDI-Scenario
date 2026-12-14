```python
# [EDIT REGION] mission controller - modify ONLY this block
# ===========================================================================


# controller parameters (tuned heuristically)
_MAX_SPEED = 1.0          # m/s
_MAX_ANG_SPEED = 0.8      # rad/s
_K_ANG = 1.5              # proportional gain for yaw error
_SAFE_DIST = 1.0          # meters – start turning when something is closer
_TURN_RATE = 0.6          # rad/s – turning speed when obstacle ahead

# keep a simple flag so we know when we have already reported “done”
_done_reported = False


def _normalize_angle(a: float) -> float:
    """Wrap angle to [-π, π]."""
    while a > math.pi:
        a -= 2.0 * math.pi
    while a < -math.pi:
        a += 2.0 * math.pi
    return a


def controller(t, pose, env):
    """
    Reactive waypoint controller.

    * Drives toward the goal while keeping a safe distance from obstacles
      seen by the forward 180° ray‑fan.
    * Stops when the robot is inside the position tolerance and its yaw
      matches the goal yaw within the yaw tolerance.
    """
    global _done_reported

    # ----------------------------------------------------------------------
    # unpack current state and mission constants
    # ----------------------------------------------------------------------
    x, y, yaw = pose
    goal_x, goal_y, goal_yaw = GOAL
    pos_tol = MISSION["position_tolerance_m"]
    yaw_tol = MISSION["yaw_tolerance_rad"]

    # ----------------------------------------------------------------------
    # check for completion
    # ----------------------------------------------------------------------
    dx = goal_x - x
    dy = goal_y - y
    dist_to_goal = math.hypot(dx, dy)
    yaw_error = _normalize_angle(goal_yaw - yaw)

    if (dist_to_goal <= pos_tol) and (abs(yaw_error) <= yaw_tol):
        # we have arrived – stop and signal done (only once)
        if not _done_reported:
            _done_reported = True
        return 0.0, 0.0, True

    # ----------------------------------------------------------------------
    # obstacle avoidance using ray‑cast data
    # ----------------------------------------------------------------------
    # request a 61‑beam 180° scan (default arguments are fine)
    scan = env.raycast_scan()
    # find the closest obstacle within a forward cone (±30°)
    min_dist = None
    min_bearing = 0.0
    for bearing, dist in scan:
        # bearing is already relative to the robot heading
        if -math.radians(30) <= bearing <= math.radians(30):
            if min_dist is None or dist < min_dist:
                min_dist = dist
                min_bearing = bearing

    # ----------------------------------------------------------------------
    # decide on linear and angular velocities
    # ----------------------------------------------------------------------
    # default: drive toward goal
    desired_yaw = math.atan2(dy, dx)
    yaw_err_to_goal = _normalize_angle(desired_yaw - yaw)

    # base angular command (proportional to yaw error)
    w = max(-_MAX_ANG_SPEED,
            min(_MAX_ANG_SPEED, _K_ANG * yaw_err_to_goal))

    # base linear speed – slower when we need to turn sharply
    v = _MAX_SPEED * max(0.0, math.cos(yaw_err_to_goal))

    # if an obstacle is too close ahead, override with a safe turn
    if min_dist is not None and min_dist < _SAFE_DIST:
        # turn away from the obstacle: positive bearing → obstacle on left → turn right
        turn_dir = -1.0 if min_bearing > 0 else 1.0
        w = turn_dir * _TURN_RATE
        # reduce forward speed while turning around the obstacle
        v = 0.2 * _MAX_SPEED

    # ----------------------------------------------------------------------
    # return command
    # ----------------------------------------------------------------------
    return v, w, False


# ========================= [END EDIT REGION] ===============================
```