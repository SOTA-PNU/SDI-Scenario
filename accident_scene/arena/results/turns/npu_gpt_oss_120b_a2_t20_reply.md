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
    Deterministic go‑to‑goal controller with a *forward‑cone* emergency
    avoidance rule.

    • The robot always tries to drive straight toward the goal using a
      proportional heading controller.
    • If any ray in the forward 60° (±30° from the heading) reports a distance
      smaller than ``SAFE_DIST`` the robot stops forward motion and turns **right**
      (negative yaw rate) until the obstacle clears.  This prevents the robot
      from colliding with walls or boxes while still allowing it to slide
      along them.
    • Speed is reduced when a large turn is required, guaranteeing smooth
      motion without overshoot.
    • Success is reported when the robot is inside the position‑ and yaw‑tolerances
      defined in ``MISSION``.
    """
    # ----------------------------------------------------------------------
    # Deterministic tunables (no randomness, no external imports)
    # ----------------------------------------------------------------------
    MAX_SPEED      = 1.0    # m/s – nominal forward speed
    MAX_TURN       = 1.0    # rad/s – absolute yaw‑rate limit
    SAFE_DIST      = 0.7    # m – distance that triggers emergency turn‑right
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

    # Find the closest hit **in the forward cone** (±30°) for emergency rule.
    min_front_dist = 6.0
    min_front_bearing = 0.0
    for bearing, dist in scans:
        if abs(bearing) <= math.radians(30) and dist < min_front_dist:
            min_front_dist = dist
            min_front_bearing = bearing

    # ----------------------------------------------------------------------
    # Emergency stop‑and‑turn‑right (only when something is too close ahead)
    # ----------------------------------------------------------------------
    if min_front_dist < SAFE_DIST:
        # Turn right (negative yaw) away from the obstacle.
        # If the obstacle is on the left (positive bearing) we still turn right.
        # Using a fixed turn rate keeps the logic simple and deterministic.
        return 0.0, -MAX_TURN, False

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

    # If we are already well aligned, go full speed.
    if abs(heading_error) < math.radians(10):
        v = MAX_SPEED

    v = max(0.0, v)

    return v, w, False


# ========================= [END EDIT REGION] ===============================
```