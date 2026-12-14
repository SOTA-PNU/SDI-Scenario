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
    Deterministic three‑stage waypoint controller.

    Stage 1 – **North** : drive straight north (positive Y) along the western
    wall (x ≈ –9 m) until a safe height (Y_SWITCH) well above all static boxes.

    Stage 2 – **East** : turn east (positive X) while keeping roughly the same Y
    coordinate, moving to the eastern wall (X_SWITCH).

    Stage 3 – **South** : head directly to the final GOAL position; once inside
    the position tolerance we only rotate to match the goal yaw.

    An emergency rule stops forward motion and turns right whenever any ray
    reports a distance smaller than SAFE_DIST, preventing collisions with the
    arena walls or boxes.

    The controller respects the speed and turn limits required by the harness
    and never commands reverse motion.
    """
    # ----------------------------------------------------------------------
    # Tunable deterministic parameters (do not use randomness)
    # ----------------------------------------------------------------------
    MAX_SPEED      = 0.9    # m/s – nominal forward speed
    MAX_TURN       = 1.0    # rad/s – absolute yaw‑rate limit
    SAFE_DIST      = 0.55   # m – distance that triggers emergency turn‑right
    Y_SWITCH       = 18.0   # m – Y coordinate where we switch from north to east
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
        # Turn right (negative yaw) while staying in place
        return 0.0, -MAX_TURN, False

    # ----------------------------------------------------------------------
    # State transitions
    # ----------------------------------------------------------------------
    if state == "north" and y >= Y_SWITCH:
        controller.state = "east"
        state = "east"
    elif state == "east" and x >= X_SWITCH:
        controller.state = "goal"
        state = "goal"

    # ----------------------------------------------------------------------
    # Helper: proportional yaw‑rate command (clamped)
    # ----------------------------------------------------------------------
    def _yaw_rate(err):
        return max(-MAX_TURN, min(MAX_TURN, KP_HEADING * err))

    # ----------------------------------------------------------------------
    # Control for each stage
    # ----------------------------------------------------------------------
    if state == "north":
        # Desired heading = +Y (π/2)
        desired = math.pi / 2
        heading_error = _wrap_angle(desired - yaw)

        # Speed scaling – slower when we need to turn a lot
        speed_factor = max(0.0, 1.0 - abs(heading_error) / (math.pi / 2))
        v = MAX_SPEED * speed_factor
        w = _yaw_rate(heading_error)

        return v, w, False

    if state == "east":
        # Desired heading = +X (0)
        desired = 0.0
        heading_error = _wrap_angle(desired - yaw)

        speed_factor = max(0.0, 1.0 - abs(heading_error) / (math.pi / 2))
        v = MAX_SPEED * speed_factor
        w = _yaw_rate(heading_error)

        return v, w, False

    # ----------------------------------------------------------------------
    # Goal stage – drive to goal, then align yaw
    # ----------------------------------------------------------------------
    dx = goal_x - x
    dy = goal_y - y
    dist_to_goal = math.hypot(dx, dy)

    # Inside position tolerance? Only need to align yaw.
    if dist_to_goal <= MISSION["position_tolerance_m"]:
        yaw_error = _wrap_angle(goal_yaw - yaw)
        if abs(yaw_error) <= MISSION["yaw_tolerance_rad"]:
            # Success – stop the robot
            return 0.0, 0.0, True
        # Rotate in place to achieve correct yaw
        return 0.0, _yaw_rate(yaw_error), False

    # Otherwise, drive toward the goal position
    goal_bearing = math.atan2(dy, dx)               # absolute bearing
    heading_error = _wrap_angle(goal_bearing - yaw)

    speed_factor = max(0.0, 1.0 - abs(heading_error) / (math.pi / 2))
    v = MAX_SPEED * speed_factor
    w = _yaw_rate(heading_error)

    # When already well aligned, go full speed
    if abs(heading_error) < math.radians(10):
        v = MAX_SPEED

    # Never command reverse motion
    v = max(0.0, v)

    return v, w, False


# ========================= [END EDIT REGION] ===============================
```