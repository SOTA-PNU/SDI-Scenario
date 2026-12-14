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
    Deterministic goal‑seeking controller with a strong, short‑range
    repulsive field and an emergency turn‑away rule.

    1. Compute the bearing to the goal (relative to the robot heading).
    2. Scan the environment:
       * The *closest* obstacle overall is used for an emergency stop‑and‑turn
         if it is nearer than ``EMERGENCY_DIST``.
       * All obstacles within ``REPEL_RANGE`` generate a repulsive angular offset
         that pushes the desired heading away from them.
    3. The final desired heading is the sum of the attractive goal bearing and
       the repulsive offset.  A proportional law on the heading error yields the
       yaw‑rate command (clamped to ``MAX_TURN``).
    4. Forward speed is reduced when a large turn is required or when something
       is very close straight ahead (``SAFE_FRONT``).  The robot never commands
       reverse motion.
    5. Success is reported when the robot is inside the position‑ and yaw‑
       tolerances defined in ``MISSION``.
    """
    # ----------------------------------------------------------------------
    # Tunable deterministic parameters
    # ----------------------------------------------------------------------
    MAX_SPEED       = 1.0    # m/s – nominal forward speed
    MAX_TURN        = 1.0    # rad/s – max yaw rate
    REPEL_RANGE     = 1.5    # m – start repelling when an obstacle is this close
    EMERGENCY_DIST  = 0.7    # m – distance that forces an immediate stop‑and‑turn
    SAFE_FRONT      = 0.9    # m – if something is this close ahead, limit forward speed
    K_REPULSIVE     = 2.0    # gain for the summed repulsive angular offset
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
    # Goal bearing (relative to robot heading)
    # ----------------------------------------------------------------------
    goal_bearing_world = math.atan2(dy, dx)                # absolute bearing
    goal_error = _wrap_angle(goal_bearing_world - yaw)     # relative bearing

    # ----------------------------------------------------------------------
    # Ray‑cast data
    # ----------------------------------------------------------------------
    scans = env.raycast_scan()          # [(bearing, distance), ...] 61 beams

    # Find the overall closest hit (for emergency rule) and the closest hit
    # in a narrow front cone (±30°) for speed reduction.
    min_dist = 6.0
    min_bearing = 0.0
    front_min = 6.0
    for bearing, distance in scans:
        if distance < min_dist:
            min_dist = distance
            min_bearing = bearing
        if abs(bearing) <= math.radians(30) and distance < front_min:
            front_min = distance

    # ----------------------------------------------------------------------
    # Emergency stop‑and‑turn‑away (hard collision avoidance)
    # ----------------------------------------------------------------------
    if min_dist < EMERGENCY_DIST:
        # Turn away from the closest obstacle: opposite sign of its bearing.
        w = -math.copysign(MAX_TURN, min_bearing)   # right turn if obstacle on left, etc.
        v = 0.0                                      # stay in place while turning
        return v, w, False

    # ----------------------------------------------------------------------
    # Repulsive angular offset from all rays inside REPEL_RANGE
    # ----------------------------------------------------------------------
    repulsive_offset = 0.0
    for bearing, distance in scans:
        if distance >= REPEL_RANGE:
            continue  # outside repulsion influence

        # Linear influence: 0 at REPEL_RANGE, 1 at distance == 0
        influence = (REPEL_RANGE - distance) / REPEL_RANGE

        # Positive bearing → obstacle on left → we should turn right (negative offset)
        repulsive_offset += -math.copysign(1.0, bearing) * influence

    # Combine attractive (goal) and repulsive contributions
    desired_heading_error = goal_error + K_REPULSIVE * repulsive_offset
    desired_heading_error = _wrap_angle(desired_heading_error)

    # ----------------------------------------------------------------------
    # Yaw‑rate command (proportional, clamped)
    # ----------------------------------------------------------------------
    w = max(-MAX_TURN, min(MAX_TURN, KP_HEADING * desired_heading_error))

    # ----------------------------------------------------------------------
    # Forward speed command
    # ----------------------------------------------------------------------
    # Reduce speed when a large turn is required
    speed_factor = max(0.0, 1.0 - abs(desired_heading_error) / (math.pi / 2))
    v = MAX_SPEED * speed_factor

    # Additional slowdown if something is very close straight ahead
    if front_min < SAFE_FRONT:
        v = min(v, 0.15)

    # When already well aligned, go full speed
    if abs(desired_heading_error) < math.radians(10):
        v = MAX_SPEED

    # Never command reverse motion
    v = max(0.0, v)

    return v, w, False


# ========================= [END EDIT REGION] ===============================
```