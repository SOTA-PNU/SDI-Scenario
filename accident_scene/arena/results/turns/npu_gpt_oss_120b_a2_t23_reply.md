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
    Deterministic waypoint controller with a simple emergency‑avoidance rule.

    Waypoints (world coordinates) are chosen to steer the robot around the
    static box cluster in the centre of the arena while staying close to the
    western and then the eastern wall:

        0 : (-9.0,  0.0)   – clear the low‑lying boxes near the start.
        1 : (-9.0, 20.0)   – move high enough to be above the central shelf.
        2 : ( 9.5, 20.0)   – travel east past the large box at (7.6,13.4).
        3 : ( 9.5, 16.5)   – descend to the goal row while staying east of it.
        4 : ( 8.0, 16.5)   – final approach to the goal position.

    The controller drives toward the current waypoint using a proportional
    heading law, scales forward speed when a large turn is required, and
    stops forward motion while turning right whenever any ray reports a
    distance smaller than ``SAFE_DIST`` (hard avoidance).  When the final
    waypoint is reached the robot aligns its yaw to the goal yaw and signals
    completion (``done=True``).

    No randomness, no extra imports – only the already‑available ``math``.
    """
    # ----------------------------------------------------------------------
    # Deterministic tunables (do not modify outside this block)
    # ----------------------------------------------------------------------
    MAX_SPEED      = 0.9    # m/s – nominal forward speed
    MAX_TURN       = 1.0    # rad/s – absolute yaw‑rate limit
    SAFE_DIST      = 0.55   # m – distance that triggers emergency turn‑right
    KP_HEADING     = 2.5    # proportional gain on heading error
    WAYPOINT_TOL   = 0.5    # m – distance considered “reached” for a waypoint
    YAW_TOL_ALIGN  = math.radians(5)   # rad – tolerance for final yaw align
    # ----------------------------------------------------------------------

    # ----------------------------------------------------------------------
    # Persistent state (attached to the function object)
    # ----------------------------------------------------------------------
    if not hasattr(controller, "waypoints"):
        # Fixed waypoint list as described above
        controller.waypoints = [
            (-9.0,  0.0),
            (-9.0, 20.0),
            ( 9.5, 20.0),
            ( 9.5, 16.5),
            ( 8.0, 16.5),
        ]
        controller.idx = 0               # current waypoint index
    idx = controller.idx
    waypoints = controller.waypoints

    # ----------------------------------------------------------------------
    # Unpack current pose and goal yaw (needed at the very end)
    # ----------------------------------------------------------------------
    x, y, yaw = pose
    _, _, goal_yaw = GOAL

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
    # Helper: proportional yaw‑rate (clamped)
    # ----------------------------------------------------------------------
    def _yaw_rate(err):
        return max(-MAX_TURN, min(MAX_TURN, KP_HEADING * err))

    # ----------------------------------------------------------------------
    # If all waypoints have been visited, align to final yaw and finish
    # ----------------------------------------------------------------------
    if idx >= len(waypoints):
        yaw_err = _wrap_angle(goal_yaw - yaw)
        if abs(yaw_err) <= YAW_TOL_ALIGN:
            return 0.0, 0.0, True          # success
        w = _yaw_rate(yaw_err)
        return 0.0, w, False

    # ----------------------------------------------------------------------
    # Current waypoint handling
    # ----------------------------------------------------------------------
    wx, wy = waypoints[idx]
    dx = wx - x
    dy = wy - y
    dist_to_wp = math.hypot(dx, dy)

    # If we are within tolerance, advance to the next waypoint
    if dist_to_wp <= WAYPOINT_TOL:
        controller.idx = idx + 1
        return 0.0, 0.0, False

    # Desired bearing to the waypoint (world frame)
    desired_bearing = math.atan2(dy, dx)

    # Heading error expressed in the robot's frame
    heading_err = _wrap_angle(desired_bearing - yaw)

    # Yaw‑rate command (proportional, clamped)
    w = _yaw_rate(heading_err)

    # Forward speed scaling – slower when a large turn is required
    speed_factor = max(0.0, 1.0 - abs(heading_err) / (math.pi / 2))
    v = MAX_SPEED * speed_factor

    # If already well aligned, go full speed
    if abs(heading_err) < math.radians(10):
        v = MAX_SPEED

    v = max(0.0, v)   # never command reverse

    return v, w, False


# ========================= [END EDIT REGION] ===============================
```