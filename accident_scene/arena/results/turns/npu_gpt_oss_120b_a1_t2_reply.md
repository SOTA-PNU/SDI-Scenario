```python
# [EDIT REGION] mission controller - modify ONLY this block
# ===========================================================================


def _normalize_angle(angle):
    """Wrap angle to the interval [-π, π]."""
    while angle > math.pi:
        angle -= 2.0 * math.pi
    while angle < -math.pi:
        angle += 2.0 * math.pi
    return angle


def controller(t, pose, env):
    """
    Reactive potential‑field controller.

    * Attractive force → goal.
    * Repulsive force → any obstacle detected by the 180° ray‑fan that is
      closer than SAFE_DIST.
    * The resulting vector is converted to a heading error, from which a
      proportional yaw‑rate (w) and a speed that is reduced when we are not
      pointing toward the goal or when an obstacle is close are generated.

    The controller stops the robot once it is inside the goal disc and the
    yaw error is within the allowed tolerance.
    """
    # ----------------------------------------------------------------------
    # 1️⃣  Constants (tuned for the arena)
    # ----------------------------------------------------------------------
    MAX_V = 1.0                     # m/s
    MAX_W = 1.0                     # rad/s
    K_W = 1.5                       # proportional gain for heading error
    SAFE_DIST = 1.0                 # m – distance at which repulsion starts
    REPULSION_GAIN = 2.0            # weight of repulsive vectors
    ATTRACTION_GAIN = 1.0           # weight of the goal vector
    MIN_SPEED_FACTOR = 0.2          # never go slower than this fraction of MAX_V

    # ----------------------------------------------------------------------
    # 2️⃣  Unpack current pose and goal
    # ----------------------------------------------------------------------
    x, y, yaw = pose
    goal_x, goal_y, goal_yaw = GOAL

    # ----------------------------------------------------------------------
    # 3️⃣  Goal‑reached test
    # ----------------------------------------------------------------------
    dx = goal_x - x
    dy = goal_y - y
    dist_to_goal = math.hypot(dx, dy)

    yaw_error_to_goal = _normalize_angle(goal_yaw - yaw)

    if (dist_to_goal <= MISSION["position_tolerance_m"] and
            abs(yaw_error_to_goal) <= MISSION["yaw_tolerance_rad"]):
        # Goal satisfied – stop and signal completion
        return 0.0, 0.0, True

    # ----------------------------------------------------------------------
    # 4️⃣  Attractive vector (goal) expressed in robot‑frame coordinates
    # ----------------------------------------------------------------------
    # Rotate world‑frame delta into robot frame
    cos_y = math.cos(-yaw)
    sin_y = math.sin(-yaw)
    gx = cos_y * dx - sin_y * dy   # forward component in robot frame
    gy = sin_y * dx + cos_y * dy   # left‑ward component in robot frame

    # Normalise to unit length (unless we are exactly on top of the goal)
    if gx == 0.0 and gy == 0.0:
        attr_x, attr_y = 0.0, 0.0
    else:
        norm = math.hypot(gx, gy)
        attr_x = (gx / norm) * ATTRACTION_GAIN
        attr_y = (gy / norm) * ATTRACTION_GAIN

    # ----------------------------------------------------------------------
    # 5️⃣  Repulsive vectors from the ray‑fan
    # ----------------------------------------------------------------------
    scan = env.raycast_scan()          # [(bearing, distance), ...]
    rep_x, rep_y = 0.0, 0.0
    min_obstacle_dist = None          # keep the closest distance for speed scaling

    for bearing, distance in scan:
        # Only consider obstacles that are nearer than SAFE_DIST
        if distance < SAFE_DIST:
            # Record the closest distance (for later speed reduction)
            if (min_obstacle_dist is None) or (distance < min_obstacle_dist):
                min_obstacle_dist = distance

            # Repulsive direction is opposite to the bearing of the hit
            away_dir = bearing + math.pi
            # Linear magnitude that grows the closer the obstacle is
            mag = (SAFE_DIST - distance) / SAFE_DIST
            rep_x += math.cos(away_dir) * mag * REPULSION_GAIN
            rep_y += math.sin(away_dir) * mag * REPULSION_GAIN

    # ----------------------------------------------------------------------
    # 6️⃣  Combine attractive and repulsive contributions
    # ----------------------------------------------------------------------
    total_x = attr_x + rep_x
    total_y = attr_y + rep_y

    # If the sum vector is zero (unlikely but possible), fall back to pure
    # heading‑to‑goal control.
    if total_x == 0.0 and total_y == 0.0:
        desired_heading = math.atan2(dy, dx)
    else:
        desired_heading = math.atan2(total_y, total_x)  # in robot frame

    # Convert desired heading back to world frame to obtain a heading error
    # (desired_heading is relative to the robot’s forward axis)
    heading_error = _normalize_angle(desired_heading)

    # ----------------------------------------------------------------------
    # 7️⃣  Yaw‑rate command (proportional)
    # ----------------------------------------------------------------------
    w = K_W * heading_error
    w = max(-MAX_W, min(MAX_W, w))

    # ----------------------------------------------------------------------
    # 8️⃣  Forward speed command
    # ----------------------------------------------------------------------
    # Base speed is reduced when we are not pointing toward the goal.
    # The factor (1 - |heading_error|/π) is 1 when heading_error == 0 and 0
    # when we are pointing opposite to the goal.
    speed_factor = 1.0 - min(1.0, abs(heading_error) / math.pi)

    # Further reduce speed if an obstacle is close.
    if min_obstacle_dist is not None:
        speed_factor *= max(MIN_SPEED_FACTOR, min_obstacle_dist / SAFE_DIST)

    v = MAX_V * speed_factor
    v = max(0.0, min(MAX_V, v))

    # ----------------------------------------------------------------------
    # 9️⃣  Return command tuple
    # ----------------------------------------------------------------------
    return v, w, False


# ========================= [END EDIT REGION] ===============================
```