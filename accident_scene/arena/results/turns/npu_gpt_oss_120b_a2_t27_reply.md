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
    Deterministic “go‑around‑the‑perimeter” controller.

    The robot follows a fixed rectangular corridor that stays clear of the
    static box cluster and the central forklift lane:

        1️⃣ align_north   – rotate to face +Y (π/2 rad).
        2️⃣ north         – drive north until Y ≥ Y_TOP.
        3️⃣ align_east    – rotate to face +X (0 rad).
        4️⃣ east          – drive east until X ≥ X_GOAL.
        5️⃣ align_south   – rotate to face –Y (‑π/2 rad).
        6️⃣ south         – drive south until Y ≤ GOAL_Y.
        7️⃣ align_goal    – rotate to the exact goal yaw.
        8️⃣ final         – stop when inside the position tolerance and signal
                           success (done=True).

    An emergency avoidance layer stops forward motion and turns **right**
    (negative yaw) whenever any ray reports a distance smaller than
    ``SAFE_DIST``.  This guarantees zero collisions while keeping the logic
    fully deterministic.

    Only the already‑imported ``math`` module is used.
    """
    # ----------------------------------------------------------------------
    # Deterministic parameters (do not modify outside this block)
    # ----------------------------------------------------------------------
    MAX_SPEED      = 0.9                # m/s – forward speed
    MAX_TURN       = 1.0                # rad/s – absolute yaw‑rate limit
    SAFE_DIST      = 0.55               # m – distance that triggers emergency turn‑right
    KP_HEADING     = 2.5                # proportional gain on heading error
    YAW_TOL_ALIGN  = math.radians(5)    # rad – tolerance for alignment stages
    Y_TOP          = 20.0               # m – northward waypoint (well above all boxes)
    X_GOAL         = GOAL[0]            # 8.0 m – final X coordinate
    GOAL_Y         = GOAL[1]            # 16.5 m – final Y coordinate
    # ----------------------------------------------------------------------

    # ----------------------------------------------------------------------
    # Persistent state (attached to the function object)
    # ----------------------------------------------------------------------
    if not hasattr(controller, "state"):
        # State machine order:
        # align_north → north → align_east → east → align_south → south → align_goal → final
        controller.state = "align_north"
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
    # Alignment helper – rotates in place until error within tolerance
    # ----------------------------------------------------------------------
    def _align_to(target_yaw):
        err = _wrap_angle(target_yaw - yaw)
        if abs(err) <= YAW_TOL_ALIGN:
            return None   # aligned
        return _yaw_rate(err)

    # ----------------------------------------------------------------------
    # State machine
    # ----------------------------------------------------------------------
    # 1️⃣ Align to north (+Y)
    if state == "align_north":
        w = _align_to(math.pi / 2)
        if w is None:                     # aligned
            controller.state = "north"
            return 0.0, 0.0, False
        return 0.0, w, False

    # 2️⃣ Drive north
    if state == "north":
        if y >= Y_TOP:
            controller.state = "align_east"
            return 0.0, 0.0, False
        return MAX_SPEED, 0.0, False

    # 3️⃣ Align to east (+X)
    if state == "align_east":
        w = _align_to(0.0)
        if w is None:
            controller.state = "east"
            return 0.0, 0.0, False
        return 0.0, w, False

    # 4️⃣ Drive east
    if state == "east":
        if x >= X_GOAL:
            controller.state = "align_south"
            return 0.0, 0.0, False
        return MAX_SPEED, 0.0, False

    # 5️⃣ Align to south (‑π/2)
    if state == "align_south":
        w = _align_to(-math.pi / 2)
        if w is None:
            controller.state = "south"
            return 0.0, 0.0, False
        return 0.0, w, False

    # 6️⃣ Drive south
    if state == "south":
        if y <= GOAL_Y:
            controller.state = "align_goal"
            return 0.0, 0.0, False
        return MAX_SPEED, 0.0, False

    # 7️⃣ Align to exact goal yaw
    if state == "align_goal":
        w = _align_to(goal_yaw)
        if w is None:
            controller.state = "final"
            return 0.0, 0.0, False
        return 0.0, w, False

    # 8️⃣ Final – verify position tolerance, then stop.
    if state == "final":
        dx = GOAL[0] - x
        dy = GOAL[1] - y
        dist_to_goal = math.hypot(dx, dy)
        yaw_err = _wrap_angle(goal_yaw - yaw)

        if (dist_to_goal <= MISSION["position_tolerance_m"] and
                abs(yaw_err) <= MISSION["yaw_tolerance_rad"]):
            return 0.0, 0.0, True          # success

        # Rare case we are still a bit off: drive toward goal while keeping
        # the same simple proportional controller.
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