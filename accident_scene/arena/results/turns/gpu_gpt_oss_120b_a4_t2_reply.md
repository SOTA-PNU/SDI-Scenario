```python
# [EDIT REGION] mission controller - modify ONLY this block
# ===========================================================================


def _wrap_angle(angle):
    """Wrap angle to the interval [-π, π]."""
    while angle > math.pi:
        angle -= 2.0 * math.pi
    while angle < -math.pi:
        angle += 2.0 * math.pi
    return angle


def _min_dist_in_range(scan, low, high):
    """
    Return the smallest distance reported by the scan for bearings in
    [low, high].  If no beam falls in the interval, return the max range (6.0).
    """
    best = 6.0
    for bearing, dist in scan:
        if low <= bearing <= high and dist < best:
            best = dist
    return best


def controller(t, pose, env):
    """
    Reactive controller that

    1. Drives toward the goal with a proportional heading controller.
    2. Uses the 180° ray‑scan to avoid obstacles:
       * If something is directly ahead, turn toward the side with more
         clearance.
       * Otherwise adds a gentle repulsive bias proportional to the inverse
         distance of nearby obstacles.
    3. Stops when position and yaw are inside the tolerances.
    """
    # ----------------------------------------------------------------------
    # Tunable constants (kept deterministic)
    # ----------------------------------------------------------------------
    MAX_SPEED = 1.0                # m/s
    MAX_TURN = 1.0                 # rad/s
    GOAL_KP = 1.5                  # proportional gain for heading to goal
    AVOID_KP = 2.0                 # gain for obstacle‑avoidance bias
    SAFE_DIST = 1.5                # start reacting when an obstacle is < this
    CRITICAL_DIST = 0.8            # emergency stop distance
    FRONT_ANGLE = 0.2              # rad, half‑width of the “front” sector

    # ----------------------------------------------------------------------
    # Pose and goal
    # ----------------------------------------------------------------------
    x, y, yaw = pose
    goal_x, goal_y, goal_yaw = GOAL

    # Vector to goal
    dx = goal_x - x
    dy = goal_y - y
    dist_to_goal = math.hypot(dx, dy)
    bearing_to_goal = math.atan2(dy, dx)          # world frame
    heading_error = _wrap_angle(bearing_to_goal - yaw)

    # ----------------------------------------------------------------------
    # Termination test
    # ----------------------------------------------------------------------
    if (dist_to_goal <= MISSION["position_tolerance_m"] and
            abs(_wrap_angle(goal_yaw - yaw)) <= MISSION["yaw_tolerance_rad"]):
        # Goal reached – stop the robot.
        return 0.0, 0.0, True

    # ----------------------------------------------------------------------
    # Sensor processing
    # ----------------------------------------------------------------------
    scan = env.raycast_scan()

    # Distances in three angular sectors
    front_dist = _min_dist_in_range(scan, -FRONT_ANGLE, FRONT_ANGLE)
    left_dist = _min_dist_in_range(scan, FRONT_ANGLE, math.pi)
    right_dist = _min_dist_in_range(scan, -math.pi, -FRONT_ANGLE)

    # ----------------------------------------------------------------------
    # Obstacle avoidance logic
    # ----------------------------------------------------------------------
    # If something is directly ahead, turn toward the clearer side and stop forward motion.
    if front_dist < SAFE_DIST:
        # Choose side with larger clearance.
        turn = MAX_TURN if left_dist > right_dist else -MAX_TURN
        speed = 0.0
    else:
        # Compute a smooth repulsive bias from all nearby obstacles.
        avoidance_bias = 0.0
        min_obstacle_dist = float("inf")
        for bearing, dist in scan:
            if dist >= 6.0:          # no hit on this beam
                continue
            # Track the closest obstacle for possible emergency stop.
            if dist < min_obstacle_dist:
                min_obstacle_dist = dist
            if dist < SAFE_DIST:
                # Inverse‑distance repulsion, pushing away from the obstacle.
                repulse = (SAFE_DIST - dist) / SAFE_DIST
                avoidance_bias += -repulse * bearing

        # Combine goal heading and avoidance.
        turn = GOAL_KP * heading_error + AVOID_KP * avoidance_bias
        # Clamp turn rate.
        turn = max(-MAX_TURN, min(MAX_TURN, turn))

        # Speed modulation:
        #   * Slow down when a large turn is required.
        #   * Reduce speed as we approach the goal.
        speed_factor = max(0.0, 1.0 - abs(turn) / (math.pi / 2))
        # Linear ramp near the goal (within 2 m).
        if dist_to_goal < 2.0:
            speed_factor *= dist_to_goal / 2.0
        speed = MAX_SPEED * speed_factor

        # Emergency stop if an obstacle is too close.
        if min_obstacle_dist < CRITICAL_DIST:
            speed = 0.0

    # ----------------------------------------------------------------------
    # Return the command
    # ----------------------------------------------------------------------
    return speed, turn, False


# ========================= [END EDIT REGION] ===============================

```