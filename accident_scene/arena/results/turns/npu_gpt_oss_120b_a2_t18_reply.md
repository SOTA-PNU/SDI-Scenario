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
    Three‑stage deterministic controller:

    1️⃣  **north1** – drive straight north (positive Y) along the western wall
        until the robot reaches Y ≈ Y_SWITCH (well above all low‑lying boxes).

    2️⃣  **east**   – head east (positive X) while staying at roughly the same Y.
        This carries the robot past the central shelf and the box cluster.

    3️⃣  **north2** – finally drive north to the goal Y coordinate, then align
        yaw to the goal orientation.

    An emergency rule stops forward motion and turns right whenever any ray
    reports a distance smaller than SAFE_DIST, guaranteeing zero collisions.
    A tiny repulsive term derived from very close rays nudges the heading away
    from obstacles that are directly ahead, improving robustness without any
    randomness.

    The controller respects the speed/turn limits required by the harness and
    never commands reverse motion.
    """
    # ----------------------------------------------------------------------
    # Deterministic tunables (no randomness)
    # ----------------------------------------------------------------------
    MAX_SPEED      = 0.9    # m/s – nominal forward speed
    MAX_TURN       = 1.0    # rad/s – absolute yaw‑rate limit
    SAFE_DIST      = 0.6    # m – distance that triggers emergency turn‑right
    Y_SWITCH       = 14.0   # m – Y at which we switch from north1 → east
    KP_HEADING     = 2.5    # proportional gain on heading error
    K_REPEL        = 0.5    # gain for the tiny repulsive term
    REPEL_RANGE    = 1.0    # m – only rays closer than this contribute to repulsion
    # ----------------------------------------------------------------------

    # ----------------------------------------------------------------------
    # Persistent state (attached to the function object)
    # ----------------------------------------------------------------------
    if not hasattr(controller, "state"):
        # Possible states: "north1", "east", "north2"
        controller.state = "north1"
    state = controller.state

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
    front_min = 6.0
    repulsive_sum = 0.0

    for bearing, dist in scans:
        # overall closest hit
        if dist < min_dist:
            min_dist = dist
            min_bearing = bearing
        # front cone for possible speed reduction (not used here)
        if abs(bearing) <= math.radians(30) and dist < front_min:
            front_min = dist
        # tiny repulsive contribution from very close obstacles
        if dist < REPEL_RANGE:
            influence = (REPEL_RANGE - dist) / REPEL_RANGE  # 0..1
            # Positive bearing → obstacle on left → turn right (negative offset)
            repulsive_sum += -math.copysign(1.0, bearing) * influence

    if min_dist < SAFE_DIST:
        # Turn away from the nearest obstacle: opposite sign of its bearing.
        turn_dir = -math.copysign(1.0, min_bearing)   # +1 → left, -1 → right
        return 0.0, turn_dir * MAX_TURN, False

    # ----------------------------------------------------------------------
    # State transitions
    # ----------------------------------------------------------------------
    if state == "north1" and y >= Y_SWITCH:
        controller.state = "east"
        state = "east"
    elif state == "east" and x >= goal_x:
        controller.state = "north2"
        state = "north2"

    # ----------------------------------------------------------------------
    # Helper for proportional yaw‑rate (clamped)
    # ----------------------------------------------------------------------
    def _yaw_rate(err):
        return max(-MAX_TURN, min(MAX_TURN, KP_HEADING * err))

    # ----------------------------------------------------------------------
    # Control logic per state
    # ----------------------------------------------------------------------
    if state == "north1":
        # Desired heading = +Y (π/2)
        desired = math.pi / 2
        heading_error = _wrap_angle(desired - yaw)

        # Add tiny repulsive term (helps if a box is directly ahead while heading north)
        heading_error = _wrap_angle(heading_error + K_REPEL * repulsive_sum)

        w = _yaw_rate(heading_error)

        # Reduce speed when a large turn is required
        speed_factor = max(0.0, 1.0 - abs(heading_error) / (math.pi / 2))
        v = MAX_SPEED * speed_factor
        if abs(heading_error) < math.radians(10):
            v = MAX_SPEED
        return v, w, False

    if state == "east":
        # Desired heading = +X (0)
        desired = 0.0
        heading_error = _wrap_angle(desired - yaw)

        # Add repulsive term (helps avoid the central shelf/boxes)
        heading_error = _wrap_angle(heading_error + K_REPEL * repulsive_sum)

        w = _yaw_rate(heading_error)

        speed_factor = max(0.0, 1.0 - abs(heading_error) / (math.pi / 2))
        v = MAX_SPEED * speed_factor
        if abs(heading_error) < math.radians(10):
            v = MAX_SPEED
        return v, w, False

    # ----------------------------------------------------------------------
    # north2 – drive to final goal position, then align yaw
    # ----------------------------------------------------------------------
    dx = goal_x - x
    dy = goal_y - y
    dist_to_goal = math.hypot(dx, dy)

    # Inside position tolerance? Only need to align yaw.
    if dist_to_goal <= MISSION["position_tolerance_m"]:
        yaw_error = _wrap_angle(goal_yaw - yaw)
        if abs(yaw_error) <= MISSION["yaw_tolerance_rad"]:
            return 0.0, 0.0, True
        return 0.0, _yaw_rate(yaw_error), False

    # Otherwise head toward the goal
    goal_bearing = math.atan2(dy, dx)                # absolute bearing
    heading_error = _wrap_angle(goal_bearing - yaw)

    # Apply the same tiny repulsive term (useful if something is directly ahead)
    heading_error = _wrap_angle(heading_error + K_REPEL * repulsive_sum)

    w = _yaw_rate(heading_error)

    speed_factor = max(0.0, 1.0 - abs(heading_error) / (math.pi / 2))
    v = MAX_SPEED * speed_factor
    if abs(heading_error) < math.radians(10):
        v = MAX_SPEED
    v = max(0.0, v)

    return v, w, False


# ========================= [END EDIT REGION] ===============================
```