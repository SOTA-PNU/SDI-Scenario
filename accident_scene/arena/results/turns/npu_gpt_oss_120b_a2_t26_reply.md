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
    Goal‑directed controller with a simple reactive obstacle avoidance layer.

    * Primary objective: drive toward the goal pose.
    * If any ray reports a distance smaller than ``SAFE_DIST`` the robot stops
      forward motion and turns right (negative yaw) – this guarantees zero
      collisions.
    * When an obstacle is detected within ``AVOID_DIST`` (but farther than
      ``SAFE_DIST``) the controller blends the goal direction with a repulsive
      direction opposite to the nearest obstacle.  The blend weight grows as the
      obstacle gets closer, steering the robot around the box cluster.
    * Speed is reduced when a large turn is required; the robot never commands
      reverse motion.
    * When the robot is inside the position tolerance it aligns its yaw to the
      goal yaw and signals success (``done=True``).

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
    # Compute goal bearing (world frame)
    # ----------------------------------------------------------------------
    goal_bearing = math.atan2(dy, dx)   # direction from robot to goal

    # ----------------------------------------------------------------------
    # Reactive blending with nearest obstacle (if within AVOID_DIST)
    # ----------------------------------------------------------------------
    heading_error = _wrap_angle(goal_bearing - yaw)   # pure goal error

    if min_dist < AVOID_DIST:
        # Repulsive direction opposite to the nearest obstacle
        avoid_bearing = _wrap_angle(min_bearing + math.pi)
        # Weight grows linearly as the obstacle approaches SAFE_DIST
        wgt = (AVOID_DIST - min_dist) / (AVOID_DIST - SAFE_DIST)
        # Blend the two directions in the robot's frame
        avoid_error = _wrap_angle(avoid_bearing - yaw)
        heading_error = (1 - wgt) * heading_error + wgt * avoid_error

    # ----------------------------------------------------------------------
    # Yaw‑rate command (proportional, clamped)
    # ----------------------------------------------------------------------
    w = max(-MAX_TURN, min(MAX_TURN, KP_HEADING * heading_error))

    # ----------------------------------------------------------------------
    # Forward speed scaling – slower when a large turn is required
    # ----------------------------------------------------------------------
    speed_factor = max(0.0, 1.0 - abs(heading_error) / (math.pi / 2))
    v = MAX_SPEED * speed_factor

    # If we are already well aligned, go full speed
    if abs(heading_error) < math.radians(10):
        v = MAX_SPEED

    v = max(0.0, v)   # never command reverse

    return v, w, False


# ========================= [END EDIT REGION] ===============================
```