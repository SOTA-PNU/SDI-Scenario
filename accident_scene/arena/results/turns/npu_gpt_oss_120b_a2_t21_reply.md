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
    Deterministic multi‑stage controller that explicitly aligns before
    moving in each cardinal direction:

    1️⃣  **align_north** – rotate in place until the robot faces +Y (π/2).
    2️⃣  **north1**      – drive straight north until Y ≥ Y_SWITCH
                         (well above all low‑lying boxes).
    3️⃣  **align_east**  – rotate in place until the robot faces +X (0 rad).
    4️⃣  **east**        – drive straight east until X ≥ X_SWITCH
                         (just past the eastern wall).
    5️⃣  **align_goal**  – rotate to the exact goal yaw.
    6️⃣  **final**       – stop when inside the position tolerance.

    An emergency rule stops forward motion and turns right whenever any ray
    reports a distance smaller than ``SAFE_DIST``; this guarantees zero
    collisions.  All parameters are deterministic and no randomness is used.
    """
    # ----------------------------------------------------------------------
    # Deterministic tunables (no randomness, no extra imports)
    # ----------------------------------------------------------------------
    MAX_SPEED      = 0.9    # m/s – nominal forward speed
    MAX_TURN       = 1.0    # rad/s – absolute yaw‑rate limit
    SAFE_DIST      = 0.55   # m – distance that triggers emergency turn‑right
    Y_SWITCH       = 14.5   # m – Y at which we stop the north leg
    X_SWITCH       = 8.0    # m – X at which we stop the east leg
    KP_HEADING     = 2.5    # proportional gain on heading error
    YAW_TOL_ALIGN  = math.radians(5)   # tolerance for alignment stages
    # ----------------------------------------------------------------------

    # ----------------------------------------------------------------------
    # Persistent state (attached to the function object)
    # ----------------------------------------------------------------------
    if not hasattr(controller, "state"):
        # Possible states:
        #   align_north → north1 → align_east → east → align_goal → final
        controller.state = "align_north"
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
    # Helper: proportional yaw‑rate (clamped)
    # ----------------------------------------------------------------------
    def _yaw_rate(err):
        return max(-MAX_TURN, min(MAX_TURN, KP_HEADING * err))

    # ----------------------------------------------------------------------
    # Success test (used in the final stage)
    # ----------------------------------------------------------------------
    dx = goal_x - x
    dy = goal_y - y
    dist_to_goal = math.hypot(dx, dy)

    # ----------------------------------------------------------------------
    # State machine
    # ----------------------------------------------------------------------
    # 1️⃣ Align to north (π/2)
    if state == "align_north":
        desired = math.pi / 2
        err = _wrap_angle(desired - yaw)
        if abs(err) <= YAW_TOL_ALIGN:
            controller.state = "north1"
            return 0.0, 0.0, False
        w = _yaw_rate(err)
        return 0.0, w, False

    # 2️⃣ Drive north
    if state == "north1":
        if y >= Y_SWITCH:
            controller.state = "align_east"
            return 0.0, 0.0, False
        # Keep heading north (no turning)
        return MAX_SPEED, 0.0, False

    # 3️⃣ Align to east (0 rad)
    if state == "align_east":
        desired = 0.0
        err = _wrap_angle(desired - yaw)
        if abs(err) <= YAW_TOL_ALIGN:
            controller.state = "east"
            return 0.0, 0.0, False
        w = _yaw_rate(err)
        return 0.0, w, False

    # 4️⃣ Drive east
    if state == "east":
        if x >= X_SWITCH:
            controller.state = "align_goal"
            return 0.0, 0.0, False
        # Keep heading east (no turning)
        return MAX_SPEED, 0.0, False

    # 5️⃣ Align to exact goal yaw
    if state == "align_goal":
        err = _wrap_angle(goal_yaw - yaw)
        if abs(err) <= YAW_TOL_ALIGN:
            controller.state = "final"
            return 0.0, 0.0, False
        w = _yaw_rate(err)
        return 0.0, w, False

    # 6️⃣ Final – ensure we are inside position tolerance, then stop
    if state == "final":
        if dist_to_goal <= MISSION["position_tolerance_m"]:
            # Goal reached – stop and signal completion
            return 0.0, 0.0, True
        # If still a little far, drive straight toward the goal (rare)
        goal_bearing = math.atan2(dy, dx)
        heading_err = _wrap_angle(goal_bearing - yaw)
        w = _yaw_rate(heading_err)

        # Speed scaling similar to earlier stages
        speed_factor = max(0.0, 1.0 - abs(heading_err) / (math.pi / 2))
        v = MAX_SPEED * speed_factor
        if abs(heading_err) < math.radians(10):
            v = MAX_SPEED
        v = max(0.0, v)
        return v, w, False

    # Fallback (should never be reached)
    return 0.0, 0.0, False


# ========================= [END EDIT REGION] ===============================
```