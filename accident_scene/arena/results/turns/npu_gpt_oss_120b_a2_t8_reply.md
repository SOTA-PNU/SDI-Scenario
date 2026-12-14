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
    Potential‑field controller with an explicit front‑obstacle safety rule.

    • Attractive vector points toward the goal.
    • Repulsive vectors are generated from every ray that hits an obstacle
      within REPEL_RANGE.  The closer the hit, the stronger the repulsion.
    • The sum defines a desired heading; a proportional law on the heading
      error yields the yaw‑rate command.
    • If the closest ray is nearer than SAFE_DIST, the robot stops forward
      motion and turns away from that obstacle (right‑hand turn for a left‑side
      obstacle and vice‑versa).  This prevents the repeated collisions seen in
      earlier attempts.
    • Success is reported when the robot is inside the position‑ and yaw‑tolerances
      defined in ``MISSION``.
    """
    # ----------------------------------------------------------------------
    # Tunable deterministic parameters
    # ----------------------------------------------------------------------
    MAX_SPEED   = 1.0    # m/s – nominal forward speed
    MAX_TURN    = 1.0    # rad/s – max yaw rate
    REPEL_RANGE = 2.0    # m – distance at which repulsion starts
    SAFE_DIST   = 0.9    # m – front‑obstacle safety threshold
    K_ATT       = 0.8    # gain for attractive vector
    K_REP       = 1.5    # gain for repulsive vectors
    KP_HEADING  = 2.0    # proportional gain on heading error
    # ----------------------------------------------------------------------

    # ----------------------------------------------------------------------
    # Unpack pose and goal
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
    # Attractive vector (in robot frame)
    # ----------------------------------------------------------------------
    goal_bearing_world = math.atan2(dy, dx)                 # absolute bearing
    goal_error = _wrap_angle(goal_bearing_world - yaw)      # relative bearing
    att_x = K_ATT * dist_to_goal * math.cos(goal_error)    # forward component
    att_y = K_ATT * dist_to_goal * math.sin(goal_error)    # lateral component

    # ----------------------------------------------------------------------
    # Repulsive vectors from ray‑cast data
    # ----------------------------------------------------------------------
    scans = env.raycast_scan()      # [(bearing, distance), ...] 61 beams
    rep_x, rep_y = 0.0, 0.0
    min_dist = 6.0                  # initialise with max_range
    min_bearing = 0.0

    for bearing, distance in scans:
        # keep track of the closest hit (used for the safety rule)
        if distance < min_dist:
            min_dist = distance
            min_bearing = bearing

        if distance >= REPEL_RANGE:
            continue  # outside repulsion influence

        # Repulsion magnitude – zero at REPEL_RANGE, grows sharply when nearer
        mag = K_REP * (1.0 / distance - 1.0 / REPEL_RANGE) / (distance ** 2)

        # Direction opposite to the bearing (away from the obstacle)
        angle = bearing + math.pi
        rep_x += mag * math.cos(angle)
        rep_y += mag * math.sin(angle)

    # ----------------------------------------------------------------------
    # Combine attractive and repulsive contributions
    # ----------------------------------------------------------------------
    total_x = att_x + rep_x
    total_y = att_y + rep_y
    desired_heading = math.atan2(total_y, total_x)   # robot‑frame heading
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

    # Safety rule: if something is very close straight ahead, stop forward motion
    # and turn away from the closest obstacle.
    if min_dist < SAFE_DIST:
        # Turn away from the obstacle: sign opposite to its bearing
        w = -math.copysign(MAX_TURN, min_bearing)
        v = 0.15  # crawl while re‑orienting

    # When already well aligned, go full speed
    if abs(heading_error) < math.radians(10):
        v = MAX_SPEED

    # Never command reverse motion
    v = max(0.0, v)

    return v, w, False


# ========================= [END EDIT REGION] ===============================
```