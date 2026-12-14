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
    Deterministic potential‑field controller with a hard emergency‑turn rule.

    1. **Goal attraction** – proportional to the vector from the robot to the
       goal (the “attractive” component).
    2. **Repulsion** – every ray whose distance is below REPEL_RANGE creates a
       repulsive angular offset that pushes the desired heading away from the
       obstacle.  The closer the hit, the stronger the offset.
    3. **Emergency avoidance** – if any ray reports a distance smaller than
       SAFE_DIST the robot stops forward motion and rotates *away* from the
       nearest obstacle (choosing the turn direction that gives the larger
       clearance).  This prevents the robot from getting stuck against a wall
       or a box.
    4. **Speed scaling** – forward speed is reduced when a large turn is
       required or when something is very close straight ahead.
    5. **Success** – when the robot is inside the position‑ and yaw‑tolerances
       defined in ``MISSION`` the controller returns ``done=True``.
    """
    # ----------------------------------------------------------------------
    # Tunable deterministic parameters
    # ----------------------------------------------------------------------
    MAX_SPEED       = 1.0    # m/s – nominal forward speed
    MAX_TURN        = 1.0    # rad/s – absolute yaw‑rate limit
    REPEL_RANGE     = 2.0    # m – start repelling when an obstacle is this close
    SAFE_DIST       = 0.6    # m – distance that forces an immediate stop‑and‑turn
    K_REPULSIVE     = 3.0    # gain for summed repulsive angular offset
    KP_HEADING      = 2.5    # proportional gain on heading error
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

    # Find the overall closest hit (for emergency rule) and also the closest
    # hit in a narrow front cone (±30°) – the latter is used only for speed
    # reduction, not for turning.
    min_dist = 6.0
    min_bearing = 0.0
    front_min = 6.0
    for bearing, dist in scans:
        if dist < min_dist:
            min_dist = dist
            min_bearing = bearing
        if abs(bearing) <= math.radians(30) and dist < front_min:
            front_min = dist

    # ----------------------------------------------------------------------
    # Emergency stop‑and‑turn‑away
    # ----------------------------------------------------------------------
    if min_dist < SAFE_DIST:
        # Turn *away* from the nearest obstacle: opposite sign of its bearing.
        turn_dir = -math.copysign(1.0, min_bearing)   # +1 → left, -1 → right
        v = 0.0
        w = turn_dir * MAX_TURN
        return v, w, False

    # ----------------------------------------------------------------------
    # Attractive heading (goal bearing, robot‑frame)
    # ----------------------------------------------------------------------
    goal_bearing_world = math.atan2(dy, dx)                # absolute bearing
    goal_error = _wrap_angle(goal_bearing_world - yaw)     # relative bearing

    # ----------------------------------------------------------------------
    # Repulsive angular offset from all rays inside REPEL_RANGE
    # ----------------------------------------------------------------------
    repulsive_offset = 0.0
    for bearing, dist in scans:
        if dist >= REPEL_RANGE:
            continue
        # Linear influence: 0 at REPEL_RANGE, 1 at distance == 0
        influence = (REPEL_RANGE - dist) / REPEL_RANGE
        # Positive bearing → obstacle on left → we should turn right (negative offset)
        repulsive_offset += -math.copysign(1.0, bearing) * influence

    # Combine attraction and repulsion
    desired_error = goal_error + K_REPULSIVE * repulsive_offset
    desired_error = _wrap_angle(desired_error)

    # ----------------------------------------------------------------------
    # Yaw‑rate command (proportional, clamped)
    # ----------------------------------------------------------------------
    w = max(-MAX_TURN, min(MAX_TURN, KP_HEADING * desired_error))

    # ----------------------------------------------------------------------
    # Forward speed command
    # ----------------------------------------------------------------------
    # Reduce speed when a large turn is required
    speed_factor = max(0.0, 1.0 - abs(desired_error) / (math.pi / 2))
    v = MAX_SPEED * speed_factor

    # Additional slowdown if something is very close straight ahead
    if front_min < 1.0:
        v = min(v, 0.2)

    # When already well aligned, go full speed
    if abs(desired_error) < math.radians(10):
        v = MAX_SPEED

    # Never command reverse motion
    v = max(0.0, v)

    return v, w, False


# ========================= [END EDIT REGION] ===============================
```