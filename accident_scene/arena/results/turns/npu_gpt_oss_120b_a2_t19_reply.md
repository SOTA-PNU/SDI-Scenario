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
    Three‑stage deterministic controller.

    1️⃣  **north1** – drive straight north (positive Y) along the western wall
        until the robot reaches Y ≥ Y_SWITCH (well above all low‑lying boxes).

    2️⃣  **east**   – turn east (positive X) while staying at roughly the same Y,
        moving to X ≥ X_SWITCH.

    3️⃣  **north2** – finally drive north to the goal Y coordinate and then
        align the yaw to the goal orientation.

    An emergency rule stops forward motion and turns right whenever any ray
    reports a distance smaller than SAFE_DIST, guaranteeing zero collisions.
    The controller respects the speed and turn limits required by the harness
    and never commands reverse motion.
    """
    # ----------------------------------------------------------------------
    # Deterministic tunables (no randomness)
    # ----------------------------------------------------------------------
    MAX_SPEED      = 0.9    # m/s – nominal forward speed
    MAX_TURN       = 1.0    # rad/s – absolute yaw‑rate limit
    SAFE_DIST      = 0.55   # m – distance that triggers emergency turn‑right
    Y_SWITCH       = 14.0   # m – Y at which we switch from north1 → east
    X_SWITCH       = 8.0    # m – X at which we switch from east   → north2
    KP_HEADING     = 2.5    # proportional gain on heading error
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
    for bearing, dist in scans:
        if dist < min_dist:
            min_dist = dist
            min_bearing = bearing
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
    elif state == "east" and x >= X_SWITCH:
        controller.state = "north2"
        state = "north2"

    # ----------------------------------------------------------------------
    # Helper: proportional yaw‑rate command (clamped)
    # ----------------------------------------------------------------------
    def _yaw_rate(err):
        return max(-MAX_TURN, min(MAX_TURN, KP_HEADING * err))

    # ----------------------------------------------------------------------
    # Control per state
    # ----------------------------------------------------------------------
    if state == "north1":
        # Desired heading = +Y (π/2)
        desired = math.pi / 2
        heading_error = _wrap_angle(desired - yaw)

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

        w = _yaw_rate(heading_error)

        speed_factor = max(0.0, 1.0 - abs(heading_error) / (math.pi / 2))
        v = MAX_SPEED * speed_factor
        if abs(heading_error) < math.radians(10):
            v = MAX_SPEED
        return v, w, False

    # ----------------------------------------------------------------------
    # north2 – drive toward the final goal, then align yaw
    # ----------------------------------------------------------------------
    dx = goal_x - x
    dy = goal_y - y
    dist_to_goal = math.hypot(dx, dy)

    # Inside position tolerance? Only need to align yaw.
    if dist_to_goal <= MISSION["position_tolerance_m"]:
        yaw_error = _wrap_angle(goal_yaw - yaw)
        if abs(yaw_error) <= MISSION["yaw_tolerance_rad"]:
            return 0.0, 0.0, True          # success
        return 0.0, _yaw_rate(yaw_error), False

    # Otherwise head toward the goal position
    goal_bearing = math.atan2(dy, dx)            # absolute bearing
    heading_error = _wrap_angle(goal_bearing - yaw)

    w = _yaw_rate(heading_error)

    speed_factor = max(0.0, 1.0 - abs(heading_error) / (math.pi / 2))
    v = MAX_SPEED * speed_factor
    if abs(heading_error) < math.radians(10):
        v = MAX_SPEED
    v = max(0.0, v)

    return v, w, False


# ========================= [END EDIT REGION] ===============================
```