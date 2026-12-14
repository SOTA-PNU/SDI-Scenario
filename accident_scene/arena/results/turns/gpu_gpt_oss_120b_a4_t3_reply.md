```python
# [EDIT REGION] mission controller - modify ONLY this block
# ===========================================================================


def _wrap_angle(angle):
    """Wrap angle into the interval [-π, π]."""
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
    Reactive controller with a simple waypoint‑detour around the large
    obstacle (arena_box_06).

    Strategy
    --------
    1. Primary goal is the mission GOAL.
    2. When the robot is approaching the region of box_06 we switch to a
       temporary sub‑goal located on the left side of the box (with a safety
       margin).  After the sub‑goal is passed we revert to the true goal.
    3. A proportional heading controller steers toward the current target.
    4. A 180° ray‑scan produces a repulsive angular bias; the bias is stronger
       than before (higher gain, shorter safe distance) to keep the robot from
       touching any static box.
    5. Forward speed is reduced when a large turn is required or when we are
       close to the goal.
    6. An emergency stop is triggered if an obstacle gets closer than
       CRITICAL_DIST.
    """
    # ----------------------------------------------------------------------
    # Tunable constants (deterministic)
    # ----------------------------------------------------------------------
    MAX_SPEED = 1.0                # m/s
    MAX_TURN = 1.0                 # rad/s
    GOAL_KP = 1.5                  # proportional gain for heading to target
    AVOID_KP = 3.0                 # gain for obstacle‑avoidance bias (more aggressive)
    SAFE_DIST = 1.2                # start reacting when an obstacle is < this (m)
    CRITICAL_DIST = 0.6            # emergency stop distance (m)
    FRONT_ANGLE = 0.2              # rad, half‑width of the “front” sector
    WAYPOINT_MARGIN = 0.5          # extra clearance from the side of box_06 (m)

    # ----------------------------------------------------------------------
    # Box 06 geometry (hard‑coded – it is the only large obstacle near the goal)
    # ----------------------------------------------------------------------
    BOX06 = {
        "x": 7.625,
        "y": 13.4,
        "w": 3.25,   # width along X
        "d": 1.0,    # depth along Y
    }

    # ----------------------------------------------------------------------
    # Pose and goal
    # ----------------------------------------------------------------------
    x, y, yaw = pose
    goal_x, goal_y, goal_yaw = GOAL

    # ----------------------------------------------------------------------
    # Determine whether we should use the waypoint (left side of box_06)
    # ----------------------------------------------------------------------
    # Define a rectangular “in‑front‑of‑box” region.  When the robot enters
    # this region we steer to the left‑hand waypoint.
    REGION_X_MIN = BOX06["x"] - BOX06["w"] / 2 - 2.0   # a little before the box
    REGION_X_MAX = BOX06["x"] + BOX06["w"] / 2 + 2.0
    REGION_Y_MIN = BOX06["y"] - BOX06["d"] / 2 - 2.0
    REGION_Y_MAX = BOX06["y"] + BOX06["d"] / 2 + 2.0

    # Left‑hand waypoint (outside the box by WAYPOINT_MARGIN)
    left_wp_x = BOX06["x"] - BOX06["w"] / 2 - WAYPOINT_MARGIN
    left_wp_y = BOX06["y"]

    # Decide current navigation target
    if (REGION_X_MIN <= x <= REGION_X_MAX and REGION_Y_MIN <= y <= REGION_Y_MAX):
        # We are in the vicinity of the large box – head for the waypoint.
        target_x, target_y = left_wp_x, left_wp_y
    else:
        # Normal mission target.
        target_x, target_y = goal_x, goal_y

    # ----------------------------------------------------------------------
    # Vector to the current target
    # ----------------------------------------------------------------------
    dx = target_x - x
    dy = target_y - y
    dist_to_target = math.hypot(dx, dy)
    bearing_to_target = math.atan2(dy, dx)          # world frame
    heading_error = _wrap_angle(bearing_to_target - yaw)

    # ----------------------------------------------------------------------
    # Termination test (only when we are really aiming for the final goal)
    # ----------------------------------------------------------------------
    if (target_x == goal_x and target_y == goal_y and
            dist_to_target <= MISSION["position_tolerance_m"] and
            abs(_wrap_angle(goal_yaw - yaw)) <= MISSION["yaw_tolerance_rad"]):
        return 0.0, 0.0, True

    # ----------------------------------------------------------------------
    # Sensor processing
    # ----------------------------------------------------------------------
    scan = env.raycast_scan()

    # Distances in three angular sectors (used for the “obstacle directly ahead” case)
    front_dist = _min_dist_in_range(scan, -FRONT_ANGLE, FRONT_ANGLE)
    left_dist = _min_dist_in_range(scan, FRONT_ANGLE, math.pi)
    right_dist = _min_dist_in_range(scan, -math.pi, -FRONT_ANGLE)

    # ----------------------------------------------------------------------
    # Obstacle avoidance logic
    # ----------------------------------------------------------------------
    if front_dist < SAFE_DIST:
        # Something is directly ahead – turn toward the side with more clearance.
        turn = MAX_TURN if left_dist > right_dist else -MAX_TURN
        speed = 0.0
    else:
        # Compute a smooth repulsive bias from all nearby obstacles.
        avoidance_bias = 0.0
        min_obstacle_dist = float("inf")
        for bearing, dist in scan:
            if dist >= 6.0:          # max_range → no hit
                continue
            if dist < min_obstacle_dist:
                min_obstacle_dist = dist
            if dist < SAFE_DIST:
                # Inverse‑distance repulsion, pushing away from the obstacle.
                repulse = (SAFE_DIST - dist) / SAFE_DIST
                avoidance_bias += -repulse * bearing

        # Combine goal heading and avoidance bias.
        turn = GOAL_KP * heading_error + AVOID_KP * avoidance_bias
        # Clamp turn rate.
        turn = max(-MAX_TURN, min(MAX_TURN, turn))

        # Speed modulation:
        #   • Reduce speed when we need to turn sharply.
        #   • Slow down as we approach the (sub)goal.
        turn_factor = 1.0 - abs(turn) / (math.pi / 2)      # [0,1]
        dist_factor = min(1.0, dist_to_target / 2.0)       # linear ramp within 2 m
        speed = MAX_SPEED * turn_factor * dist_factor

        # Emergency stop if an obstacle is too close.
        if min_obstacle_dist < CRITICAL_DIST:
            speed = 0.0

    # ----------------------------------------------------------------------
    # Return the command
    # ----------------------------------------------------------------------
    return speed, turn, False


# ========================= [END EDIT REGION] ===============================

```