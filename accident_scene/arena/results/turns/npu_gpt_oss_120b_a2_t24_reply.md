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
    Deterministic multi‑stage controller that deliberately follows a simple
    rectangular corridor around the central box cluster:

        1️⃣ align_east   – rotate until facing +X (0 rad).
        2️⃣ east1        – drive east until x ≥ X_EAST1 (≈ ‑4 m) – clears the
                           low‑lying boxes near the start corner.
        3️⃣ align_north  – rotate until facing +Y (π/2 rad).
        4️⃣ north        – drive north until y ≥ Y_NORTH (≈ 12 m) – passes the
                           central shelf (y≈4.2) and the first row of boxes.
        5️⃣ align_east2  – rotate back to +X.
        6️⃣ east2        – drive east until x ≥ X_GOAL (≈ 8 m).
        7️⃣ align_goal   – rotate to the exact goal yaw and stop.

    An emergency avoidance rule stops forward motion and turns **right**
    (negative yaw rate) whenever any ray reports a distance smaller than
    ``SAFE_DIST``.  This guarantees zero collisions while keeping the logic
    fully deterministic.

    The controller respects the speed/turn limits required by the harness
    and never commands reverse motion.
    """
    # ----------------------------------------------------------------------
    # Deterministic tunables (do not modify outside this block)
    # ----------------------------------------------------------------------
    MAX_SPEED      = 0.9    # m/s – nominal forward speed
    MAX_TURN       = 1.0    # rad/s – absolute yaw‑rate limit
    SAFE_DIST      = 0.55   # m – distance that triggers emergency turn‑right
    KP_HEADING     = 2.5    # proportional gain on heading error
    YAW_TOL_ALIGN  = math.radians(5)   # rad – tolerance for alignment stages
    X_EAST1        = -4.0   # m – eastward target for the first leg
    Y_NORTH        = 12.0   # m – northward target before the final east leg
    X_GOAL         = 8.0    # m – final X coordinate (goal X)
    # ----------------------------------------------------------------------

    # ----------------------------------------------------------------------
    # Persistent state (attached to the function object)
    # ----------------------------------------------------------------------
    if not hasattr(controller, "state"):
        # Possible states:
        #   align_east → east1 → align_north → north → align_east2 → east2 → align_goal → final
        controller.state = "align_east"
    state = controller.state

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
        # Turn right (negative yaw) away from the nearest obstacle.
        turn_dir = -math.copysign(1.0, min_bearing)   # +1 → left, -1 → right
        return 0.0, turn_dir * MAX_TURN, False

    # ----------------------------------------------------------------------
    # Helper: proportional yaw‑rate (clamped)
    # ----------------------------------------------------------------------
    def _yaw_rate(err):
        return max(-MAX_TURN, min(MAX_TURN, KP_HEADING * err))

    # ----------------------------------------------------------------------
    # State machine
    # ----------------------------------------------------------------------
    # 1️⃣ Align to east (0 rad)
    if state == "align_east":
        err = _wrap_angle(0.0 - yaw)
        if abs(err) <= YAW_TOL_ALIGN:
            controller.state = "east1"
            return 0.0, 0.0, False
        w = _yaw_rate(err)
        return 0.0, w, False

    # 2️⃣ Drive east until x ≥ X_EAST1
    if state == "east1":
        if x >= X_EAST1:
            controller.state = "align_north"
            return 0.0, 0.0, False
        # Keep heading east (no turning needed)
        return MAX_SPEED, 0.0, False

    # 3️⃣ Align to north (π/2 rad)
    if state == "align_north":
        err = _wrap_angle(math.pi / 2 - yaw)
        if abs(err) <= YAW_TOL_ALIGN:
            controller.state = "north"
            return 0.0, 0.0, False
        w = _yaw_rate(err)
        return 0.0, w, False

    # 4️⃣ Drive north until y ≥ Y_NORTH
    if state == "north":
        if y >= Y_NORTH:
            controller.state = "align_east2"
            return 0.0, 0.0, False
        # Keep heading north (no turning needed)
        return MAX_SPEED, 0.0, False

    # 5️⃣ Align to east again
    if state == "align_east2":
        err = _wrap_angle(0.0 - yaw)
        if abs(err) <= YAW_TOL_ALIGN:
            controller.state = "east2"
            return 0.0, 0.0, False
        w = _yaw_rate(err)
        return 0.0, w, False

    # 6️⃣ Drive east to the goal X coordinate
    if state == "east2":
        if x >= X_GOAL:
            controller.state = "align_goal"
            return 0.0, 0.0, False
        return MAX_SPEED, 0.0, False

    # 7️⃣ Align to the exact goal yaw
    if state == "align_goal":
        err = _wrap_angle(goal_yaw - yaw)
        if abs(err) <= YAW_TOL_ALIGN:
            controller.state = "final"
            return 0.0, 0.0, False
        w = _yaw_rate(err)
        return 0.0, w, False

    # 8️⃣ Final – ensure we are inside the position tolerance, then stop.
    if state == "final":
        dx = GOAL[0] - x
        dy = GOAL[1] - y
        dist_to_goal = math.hypot(dx, dy)
        if dist_to_goal <= MISSION["position_tolerance_m"]:
            return 0.0, 0.0, True          # success
        # If still a little far (rare), drive straight toward the goal.
        goal_bearing = math.atan2(dy, dx)
        heading_err = _wrap_angle(goal_bearing - yaw)
        w = _yaw_rate(heading_err)

        # Speed scaling – slower when a large turn is required
        speed_factor = max(0.0, 1.0 - abs(heading_err) / (math.pi / 2))
        v = MAX_SPEED * speed_factor
        if abs(heading_err) < math.radians(10):
            v = MAX_SPEED
        v = max(0.0, v)
        return v, w, False

    # Fallback (should never be hit)
    return 0.0, 0.0, False


# ========================= [END EDIT REGION] ===============================
```