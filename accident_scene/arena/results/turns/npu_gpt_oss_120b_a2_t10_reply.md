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
    Simple bug‑like controller with strong repulsion and an emergency turn‑away
    rule.

    1. **Goal seeking** – proportional heading toward the goal.
    2. **Repulsion** – every ray inside REPEL_RANGE pushes the heading away
       from the obstacle (the closer the hit, the stronger the push).
    3. **Emergency avoidance** – if any ray reports a distance smaller than
       EMERGENCY_DIST, the robot stops forward motion and rotates away from the
       closest obstacle (choosing the direction with the larger clearance).
    4. Success – robot is inside the position‑ and yaw‑tolerances from ``MISSION``.
    """
    # ----------------------------------------------------------------------
    # Deterministic tunables (feel free to adjust if needed)
    # ----------------------------------------------------------------------
    MAX_SPEED      = 0.6    # m/s – nominal forward speed
    MAX_TURN       = 1.0    # rad/s – max yaw rate
    REPEL_RANGE    = 1.5    # m – start repelling when something is this close
    EMERGENCY_DIST = 0.45   # m – distance that triggers stop‑and‑turn
    SAFE_FRONT     = 0.7    # m – reduce forward speed if something is very close ahead
    K_REPULSIVE    = 1.0    # gain for the summed repulsive angular offset
    KP_HEADING     = 2.5    # proportional gain on final heading error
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
    # Compute goal bearing relative to robot heading
    # ----------------------------------------------------------------------
    goal_bearing_world = math.atan2(dy, dx)                # absolute bearing
    goal_error = _wrap_angle(goal_bearing_world - yaw)     # relative bearing

    # ----------------------------------------------------------------------
    # Ray‑cast data
    # ----------------------------------------------------------------------
    scans = env.raycast_scan()          # [(bearing, distance), ...] 61 beams

    # Find the closest hit overall (used for emergency rule)
    min_dist = 6.0
    min_bearing = 0.0
    for bearing, distance in scans:
        if distance < min_dist:
            min_dist = distance
            min_bearing = bearing

    # ----------------------------------------------------------------------
    # Emergency stop‑and‑turn‑away (collision avoidance)
    # ----------------------------------------------------------------------
    if min_dist < EMERGENCY_DIST:
        # Turn away from the closest obstacle: opposite sign of its bearing
        w = -math.copysign(MAX_TURN, min_bearing)   # left turn if obstacle on right, etc.
        v = 0.0                                      # stay in place while turning
        return v, w, False

    # ----------------------------------------------------------------------
    # Repulsive angular offset from all rays inside REPEL_RANGE
    # ----------------------------------------------------------------------
    repulsive_offset = 0.0
    front_min = 6.0  # keep track of the closest distance straight ahead (±15°)

    for bearing, distance in scans:
        # Track the nearest obstacle in a narrow front cone for speed reduction
        if abs(bearing) < math.radians(15) and distance < front_min:
            front_min = distance

        if distance >= REPEL_RANGE:
            continue  # outside repulsion influence

        # Influence grows the nearer the hit (linear scaling)
        influence = (REPEL_RANGE - distance) / REPEL_RANGE  # in (0,1]

        # Repulsive direction is opposite to the bearing.
        # Positive bearing → obstacle on left → turn right → negative offset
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
        v = min(v, 0.1)

    # When already well aligned, go full speed
    if abs(desired_heading_error) < math.radians(10):
        v = MAX_SPEED

    # Never command reverse motion
    v = max(0.0, v)

    return v, w, False


# ========================= [END EDIT REGION] ===============================
```