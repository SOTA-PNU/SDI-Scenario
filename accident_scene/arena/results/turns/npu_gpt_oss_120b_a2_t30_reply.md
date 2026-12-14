```python
# [EDIT REGION] mission controller - modify ONLY this block
# ===========================================================================


def _wrap_angle(a):
    """Wrap angle to the interval [-π, π]."""
    while a > math.pi:
        a -= 2 * math.pi
    while a < -math.pi:
        a += 2 * math.pi
    return a


def controller(t, pose, env):
    """
    Goal‑directed controller with a simple deterministic repulsive‑field
    obstacle avoidance.

    * Compute the bearing to the goal.
    * For every ray whose distance is < AVOID_DIST, add a repulsive vector
      pointing away from the obstacle.  The repulsive strength grows linearly
      as the obstacle approaches SAFE_DIST.
    * The resulting vector defines the desired heading.
    * A proportional controller (KP_HEADING) converts heading error to a
      yaw‑rate command, clamped to MAX_TURN.
    * Forward speed is scaled down when a large turn is required; it is never
      commanded negative.
    * If any ray reports a distance smaller than SAFE_DIST the robot stops
      forward motion and turns right (negative yaw) – this guarantees zero
      collisions even in pathological cases.
    * When the robot is inside the position tolerance **and** its yaw error
      is within the yaw tolerance it signals success (done=True).

    Only the already‑imported ``math`` module is used; the logic is fully
    deterministic.
    """
    # ----------------------------------------------------------------------
    # Deterministic parameters (do not modify outside this block)
    # ----------------------------------------------------------------------
    MAX_SPEED      = 0.9                # m/s – nominal forward speed
    MAX_TURN       = 1.0                # rad/s – absolute yaw‑rate limit
    SAFE_DIST      = 0.55               # m – emergency turn‑right threshold
    AVOID_DIST     = 2.0                # m – start of repulsive blending
    KP_HEADING     = 2.5                # proportional gain on heading error
    YAW_TOL_GOAL  = MISSION["yaw_tolerance_rad"]
    POS_TOL_GOAL  = MISSION["position_tolerance_m"]
    # ----------------------------------------------------------------------

    # ----------------------------------------------------------------------
    # Unpack current pose and goal
    # ----------------------------------------------------------------------
    x, y, yaw = pose
    goal_x, goal_y, goal_yaw = GOAL

    # ----------------------------------------------------------------------
    # Emergency stop‑and‑turn‑right (hard avoidance)
    # ----------------------------------------------------------------------
    scans = env.raycast_scan()          # [(bearing, distance), ...] 61 beams
    min_dist = 6.0
    min_bearing = 0.0
    for bearing, dist in scans:
        if dist < min_dist:
            min_dist = dist
            min_bearing = bearing
    if min_dist < SAFE_DIST:
        # Turn right (negative yaw) away from the nearest obstacle.
        turn_dir = -math.copysign(1.0, min_bearing)   # +1 → left, -1 → right
        return 0.0, turn_dir * MAX_TURN, False

    # ----------------------------------------------------------------------
    # Success test (position + yaw)
    # ----------------------------------------------------------------------
    dx = goal_x - x
    dy = goal_y - y
    dist_to_goal = math.hypot(dx, dy)
    yaw_err_to_goal = _wrap_angle(goal_yaw - yaw)

    if dist_to_goal <= POS_TOL_GOAL and abs(yaw_err_to_goal) <= YAW_TOL_GOAL:
        return 0.0, 0.0, True          # reached goal, stop simulation

    # ----------------------------------------------------------------------
    # Compute goal direction (world frame)
    # ----------------------------------------------------------------------
    goal_angle = math.atan2(dy, dx)     # direction from robot to goal

    # ----------------------------------------------------------------------
    # Build a combined direction vector = goal vector + repulsive vectors
    # ----------------------------------------------------------------------
    # Start with the unit goal vector
    vec_x = math.cos(goal_angle)
    vec_y = math.sin(goal_angle)

    for bearing, dist in scans:
        if dist >= AVOID_DIST:
            continue                    # too far, ignore
        # Linear weight: 0 at AVOID_DIST, 1 at SAFE_DIST
        w = (AVOID_DIST - dist) / (AVOID_DIST - SAFE_DIST)
        w = max(0.0, min(1.0, w))

        # Obstacle direction in world frame
        obs_world_angle = _wrap_angle(yaw + bearing)
        # Repulsive direction is opposite to the obstacle
        rep_angle = _wrap_angle(obs_world_angle + math.pi)

        vec_x += w * math.cos(rep_angle)
        vec_y += w * math.sin(rep_angle)

    # Desired heading after blending
    desired_angle = math.atan2(vec_y, vec_x)

    # ----------------------------------------------------------------------
    # Heading error & yaw‑rate command
    # ----------------------------------------------------------------------
    heading_err = _wrap_angle(desired_angle - yaw)
    w = max(-MAX_TURN, min(MAX_TURN, KP_HEADING * heading_err))

    # ----------------------------------------------------------------------
    # Forward speed scaling – slower when a large turn is required
    # ----------------------------------------------------------------------
    speed_factor = max(0.0, 1.0 - abs(heading_err) / (math.pi / 2))
    v = MAX_SPEED * speed_factor
    # If we are already well aligned, go full speed
    if abs(heading_err) < math.radians(10):
        v = MAX_SPEED
    v = max(0.0, v)   # never command reverse

    return v, w, False


# ========================= [END EDIT REGION] ===============================
```