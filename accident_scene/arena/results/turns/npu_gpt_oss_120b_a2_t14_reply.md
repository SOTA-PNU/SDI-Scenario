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
    Simple high‑level state‑machine controller.

    1. **North** – drive straight north (positive Y) along the western wall
       until the robot reaches a safe height (y ≈ 12 m).
    2. **East** – turn east (positive X) while staying at roughly the same Y
       until we are near the goal X coordinate.
    3. **Goal** – head directly to the goal position; once inside the
       position tolerance we only rotate to match the goal yaw.
    4. **Emergency avoidance** – if any ray reports a distance smaller than
       ``SAFE_DIST`` the robot stops forward motion and turns right (negative
       yaw rate) until the obstacle clears.

    The controller never commands reverse motion and respects the speed and
    turn limits required by the harness.
    """
    # ----------------------------------------------------------------------
    # Deterministic tunables
    # ----------------------------------------------------------------------
    MAX_SPEED      = 0.9    # m/s – nominal forward speed
    MAX_TURN       = 1.0    # rad/s – max yaw rate
    SAFE_DIST      = 0.55   # m – distance that triggers emergency turn‑right
    TURN_SPEED     = 1.0    # rad/s – yaw rate used during emergency turn
    Y_SWITCH       = 12.0   # m – Y coordinate where we switch from north to east
    X_SWITCH       = 7.5    # m – X coordinate where we consider ourselves east‑ward
    KP_HEADING     = 2.5    # proportional gain on heading error
    # ----------------------------------------------------------------------

    # ----------------------------------------------------------------------
    # Persistent state (attached to the function object)
    # ----------------------------------------------------------------------
    if not hasattr(controller, "state"):
        # Possible states: "north", "east", "goal"
        controller.state = "north"
    state = controller.state

    # ----------------------------------------------------------------------
    # Unpack current pose
    # ----------------------------------------------------------------------
    x, y, yaw = pose
    goal_x, goal_y, goal_yaw = GOAL

    # ----------------------------------------------------------------------
    # Emergency stop‑and‑turn‑right (hard avoidance)
    # ----------------------------------------------------------------------
    scans = env.raycast_scan()          # [(bearing, distance), ...] 61 beams
    min_dist = 6.0
    for bearing, dist in scans:
        if dist < min_dist:
            min_dist = dist
    if min_dist < SAFE_DIST:
        # Turn right (negative yaw) while staying in place
        return 0.0, -TURN_SPEED, False

    # ----------------------------------------------------------------------
    # State transition logic
    # ----------------------------------------------------------------------
    if state == "north" and y >= Y_SWITCH:
        controller.state = "east"
        state = "east"
    elif state == "east" and x >= X_SWITCH:
        controller.state = "goal"
        state = "goal"

    # ----------------------------------------------------------------------
    # Helper to compute a proportional yaw‑rate command
    # ----------------------------------------------------------------------
    def _yaw_rate_to_error(err):
        return max(-MAX_TURN, min(MAX_TURN, KP_HEADING * err))

    # ----------------------------------------------------------------------
    # Control for each state
    # ----------------------------------------------------------------------
    if state == "north":
        # Desired heading = +Y (π/2)
        desired = math.pi / 2
        heading_error = _wrap_angle(desired - yaw)

        # Speed reduction when we need to turn a lot
        speed_factor = max(0.0, 1.0 - abs(heading_error) / (math.pi / 2))
        v = MAX_SPEED * speed_factor
        w = _yaw_rate_to_error(heading_error)

        return v, w, False

    if state == "east":
        # Desired heading = +X (0)
        desired = 0.0
        heading_error = _wrap_angle(desired - yaw)

        speed_factor = max(0.0, 1.0 - abs(heading_error) / (math.pi / 2))
        v = MAX_SPEED * speed_factor
        w = _yaw_rate_to_error(heading_error)

        return v, w, False

    # ----------------------------------------------------------------------
    # Goal state – first drive to the goal position, then align yaw
    # ----------------------------------------------------------------------
    dx = goal_x - x
    dy = goal_y - y
    dist_to_goal = math.hypot(dx, dy)

    # If we are inside the position tolerance, only rotate to match goal yaw
    if dist_to_goal <= MISSION["position_tolerance_m"]:
        yaw_error = _wrap_angle(goal_yaw - yaw)
        if abs(yaw_error) <= MISSION["yaw_tolerance_rad"]:
            # Success – stop the robot
            return 0.0, 0.0, True
        # Rotate in place to achieve correct yaw
        v = 0.0
        w = _yaw_rate_to_error(yaw_error)
        return v, w, False

    # Otherwise, drive toward the goal position
    goal_bearing_world = math.atan2(dy, dx)                # absolute bearing
    heading_error = _wrap_angle(goal_bearing_world - yaw)

    speed_factor = max(0.0, 1.0 - abs(heading_error) / (math.pi / 2))
    v = MAX_SPEED * speed_factor
    w = _yaw_rate_to_error(heading_error)

    # When already well aligned, go full speed
    if abs(heading_error) < math.radians(10):
        v = MAX_SPEED

    # Never command reverse motion
    v = max(0.0, v)

    return v, w, False


# ========================= [END EDIT REGION] ===============================
```