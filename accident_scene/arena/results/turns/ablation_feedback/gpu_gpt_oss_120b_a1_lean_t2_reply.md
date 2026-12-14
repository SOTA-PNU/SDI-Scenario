```python
# [EDIT REGION] mission controller - modify ONLY this block
# ===========================================================================


def _wrap_angle(angle):
    """Wrap angle to [-π, π]."""
    return (angle + math.pi) % (2 * math.pi) - math.pi


def controller(t, pose, env):
    """
    Proportional go‑to‑goal controller with simple potential‑field obstacle
    avoidance based on the forward ray‑cast fan.

    Returns:
        v (float): forward speed [m/s]
        w (float): yaw rate [rad/s]
        done (bool): True when the robot is inside the goal tolerance.
    """
    # ----------------------------------------------------------------------
    # Tunable parameters – kept modest to stay safe in the cluttered arena.
    # ----------------------------------------------------------------------
    MAX_SPEED = 1.2            # m/s
    MAX_TURN = 1.0             # rad/s
    KP_ANGLE = 2.0             # proportional gain for heading error
    ATTRACTION_GAIN = 1.0      # weight of the goal vector
    REPULSION_GAIN = 0.8       # weight of obstacle repulsion
    REPULSE_RANGE = 2.0        # meters – only obstacles closer than this push back
    MIN_DIST_FOR_STOP = 0.45   # meters – stop forward motion if something is this close
    # ----------------------------------------------------------------------

    x, y, yaw = pose
    goal_x, goal_y, goal_yaw = GOAL

    # ----- Goal vector ----------------------------------------------------
    dx = goal_x - x
    dy = goal_y - y
    distance_to_goal = math.hypot(dx, dy)
    target_angle = math.atan2(dy, dx)
    angle_to_goal = _wrap_angle(target_angle - yaw)

    # Check termination condition
    if (distance_to_goal <= MISSION["position_tolerance_m"] and
            abs(_wrap_angle(goal_yaw - yaw)) <= MISSION["yaw_tolerance_rad"]):
        return 0.0, 0.0, True

    # Attractive component (pointing toward the goal)
    att_x = ATTRACTION_GAIN * math.cos(target_angle)
    att_y = ATTRACTION_GAIN * math.sin(target_angle)

    # ----- Obstacle repulsion ---------------------------------------------
    scans = env.raycast_scan()          # list of (bearing, distance)
    rep_x, rep_y = 0.0, 0.0
    min_dist = float('inf')

    for bearing, dist in scans:
        if dist >= REPULSE_RANGE:
            continue
        # keep track of the closest obstacle for a hard stop
        if dist < min_dist:
            min_dist = dist
        # Global direction to the obstacle
        obs_angle = yaw + bearing
        # Unit vector from robot to obstacle
        ux = math.cos(obs_angle)
        uy = math.sin(obs_angle)
        # Repulsive magnitude – stronger the nearer the obstacle
        magnitude = REPULSION_GAIN * (1.0 / dist - 1.0 / REPULSE_RANGE)
        # Add the opposite (away from obstacle) vector
        rep_x -= magnitude * ux
        rep_y -= magnitude * uy

    # Combine attractive and repulsive vectors
    tot_x = att_x + rep_x
    tot_y = att_y + rep_y

    # Desired heading from the resultant vector
    desired_angle = math.atan2(tot_y, tot_x)
    angle_error = _wrap_angle(desired_angle - yaw)

    # ----- Command generation -----------------------------------------------
    # Yaw rate command
    w = max(-MAX_TURN, min(MAX_TURN, KP_ANGLE * angle_error))

    # Forward speed command – reduced when not facing the desired direction
    # and when an obstacle is very close.
    speed_factor = max(0.0, math.cos(angle_error))
    v = MAX_SPEED * speed_factor

    # Scale speed down as we approach the goal
    v *= min(1.0, distance_to_goal / 5.0)

    # Hard stop if something is directly ahead and too close
    if min_dist < MIN_DIST_FOR_STOP:
        v = 0.0

    return v, w, False


# ========================= [END EDIT REGION] ===============================
```