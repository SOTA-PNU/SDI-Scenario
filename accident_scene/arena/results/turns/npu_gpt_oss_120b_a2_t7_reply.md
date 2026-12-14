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
    Potential‑field controller with a very small safety stop.

    * Attractive vector points to the goal.
    * Repulsive vectors are generated from every ray that hits an obstacle
      within REPEL_RANGE.  The closer the hit, the stronger the repulsion.
    * The sum of attractive and repulsive vectors defines a desired heading.
    * Yaw‑rate is proportional to the heading error (clamped to MAX_TURN).
    * Forward speed is reduced when a large turn is required or when an
      obstacle is very close straight ahead (FRONT_SAFE).  In the latter case
      the robot stops forward motion and relies on the heading controller to
      turn away.
    * The mission succeeds when the robot is inside the position‑ and yaw‑
      tolerances defined in ``MISSION``.
    """
    # ----------------------------------------------------------------------
    # Tunable parameters (kept deterministic)
    # ----------------------------------------------------------------------
    MAX_SPEED   = 1.0    # m/s
    MAX_TURN    = 1.0    # rad/s
    REPEL_RANGE = 2.5    # m – start repelling when something is this close
    FRONT_SAFE  = 0.6    # m – stop forward motion if something nearer ahead
    K_ATT       = 0.5    # gain for the attractive vector
    K_REP       = 0.8    # gain for the repulsive vectors
    KP_HEADING  = 2.5    # proportional gain on heading error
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
    # Compute attractive vector (in robot frame)
    # ----------------------------------------------------------------------
    goal_bearing_world = math.atan2(dy, dx)                # absolute bearing
    goal_error = _wrap_angle(goal_bearing_world - yaw)    # relative bearing
    att_x = K_ATT * dist_to_goal * math.cos(goal_error)   # forward component
    att_y = K_ATT * dist_to_goal * math.sin(goal_error)   # lateral component

    # ----------------------------------------------------------------------
    # Compute repulsive vectors from ray‑cast data
    # ----------------------------------------------------------------------
    scans = env.raycast_scan()        # [(bearing, distance), ...] 61 beams
    rep_x, rep_y = 0.0, 0.0           # robot‑frame accumulation
    front_min = 6.0                   # initialise with max_range

    for bearing, distance in scans:
        # keep track of the closest object straight ahead (±15°)
        if abs(bearing) < math.radians(15) and distance < front_min:
            front_min = distance

        if distance >= REPEL_RANGE:
            continue                # no repulsion beyond the influence radius

        # magnitude grows sharply the closer the hit (inverse‑square‑like)
        # (1/d - 1/R) is zero at distance == REPEL_RANGE
        mag = K_REP * (1.0 / distance - 1.0 / REPEL_RANGE) / (distance ** 2)

        # direction opposite to the bearing (away from the obstacle)
        angle = bearing + math.pi
        rep_x += mag * math.cos(angle)
        rep_y += mag * math.sin(angle)

    # ----------------------------------------------------------------------
    # Combine attractive and repulsive contributions
    # ----------------------------------------------------------------------
    total_x = att_x + rep_x
    total_y = att_y + rep_y

    desired_heading = math.atan2(total_y, total_x)   # in robot frame
    heading_error = _wrap_angle(desired_heading)

    # ----------------------------------------------------------------------
    # Yaw‑rate command (proportional, limited)
    # ----------------------------------------------------------------------
    w = max(-MAX_TURN, min(MAX_TURN, KP_HEADING * heading_error))

    # ----------------------------------------------------------------------
    # Forward speed command
    # ----------------------------------------------------------------------
    # Reduce speed when a large turn is required
    speed_factor = max(0.0, 1.0 - abs(heading_error) / (math.pi / 2))
    v = MAX_SPEED * speed_factor

    # If something is very close straight ahead, stop forward motion
    if front_min < FRONT_SAFE:
        v = 0.0

    # When we are already well aligned, go full speed
    if abs(heading_error) < math.radians(10):
        v = MAX_SPEED

    # Never command reverse motion
    v = max(0.0, v)

    return v, w, False


# ========================= [END EDIT REGION] ===============================
```