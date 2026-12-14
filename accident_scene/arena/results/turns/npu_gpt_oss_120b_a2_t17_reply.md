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
    Deterministic goal‑seeking controller with a very conservative
    short‑range avoidance rule.

    * If any ray reports a distance smaller than SAFE_DIST the robot stops
      forward motion and turns **right** (negative yaw rate) until the obstacle
      clears.  The turn direction is chosen to be opposite the bearing of the
      closest hit, which guarantees the robot rotates away from the obstacle.
    * Otherwise the robot drives toward the GOAL with a proportional heading
      controller.  Forward speed is reduced when a large turn is required so
      that the robot does not slam into obstacles while turning.
    * Success is reported when the robot is inside the position‑ and yaw‑tolerances
      defined in ``MISSION``.
    """
    # ----------------------------------------------------------------------
    # Tunable deterministic parameters (do not use randomness)
    # ----------------------------------------------------------------------
    MAX_SPEED      = 0.9    # m/s – nominal forward speed
    MAX_TURN       = 1.0    # rad/s – absolute yaw‑rate limit
    SAFE_DIST      = 0.8    # m – distance that triggers emergency turn‑right
    KP_HEADING     = 2.5    # proportional gain on heading error
    # ----------------------------------------------------------------------

    # ----------------------------------------------------------------------
    # Unpack current pose and goal
    # ----------------------------------------------------------------------
    x, y, yaw = pose
    goal_x, goal_y, goal_yaw = GOAL

    # ----------------------------------------------------------------------
    # Success test
    # ----------------------------------------------------------------------
    dx = goal_x - x
    dy = goal_y - y
    dist_to_goal = math.hypot(dx, dy)
    if (dist_to_goal <= MISSION["position_tolerance_m"] and
            abs(_wrap_angle(goal_yaw - yaw)) <= MISSION["yaw_tolerance_rad"]):
        return 0.0, 0.0, True

    # ----------------------------------------------------------------------
    # Scan the environment
    # ----------------------------------------------------------------------
    scans = env.raycast_scan()          # [(bearing, distance), ...] 61 beams

    # Find the overall closest hit (for the emergency rule) and also keep the
    # bearing of that hit so we can turn away from it.
    min_dist = 6.0
    min_bearing = 0.0
    for bearing, dist in scans:
        if dist < min_dist:
            min_dist = dist
            min_bearing = bearing

    # ----------------------------------------------------------------------
    # Emergency stop‑and‑turn‑right (hard avoidance)
    # ----------------------------------------------------------------------
    if min_dist < SAFE_DIST:
        # Turn away from the nearest obstacle: opposite sign of its bearing.
        turn_dir = -math.copysign(1.0, min_bearing)   # +1 → left, -1 → right
        v = 0.0
        w = turn_dir * MAX_TURN
        return v, w, False

    # ----------------------------------------------------------------------
    # Normal goal‑directed control
    # ----------------------------------------------------------------------
    # Desired bearing to the goal (world frame)
    goal_bearing_world = math.atan2(dy, dx)

    # Heading error expressed in the robot's frame
    heading_error = _wrap_angle(goal_bearing_world - yaw)

    # Proportional yaw‑rate, clamped to the allowed maximum
    w = max(-MAX_TURN, min(MAX_TURN, KP_HEADING * heading_error))

    # Forward speed scaling:
    #   - Reduce speed when a large turn is required.
    #   - Never command reverse motion.
    speed_factor = max(0.0, 1.0 - abs(heading_error) / (math.pi / 2))
    v = MAX_SPEED * speed_factor

    # If we are already well aligned, go full speed
    if abs(heading_error) < math.radians(10):
        v = MAX_SPEED

    v = max(0.0, v)

    return v, w, False


# ========================= [END EDIT REGION] ===============================
```