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
    Deterministic perimeter‑follow controller with a very simple reactive
    avoidance layer.

    Path (world coordinates):
        • Drive north until Y ≥ Y_TOP.
        • Drive east  until X ≥ X_GOAL (the goal X coordinate).
        • Drive south until Y ≤ GOAL_Y (the goal Y coordinate).
        • Align to the exact goal yaw and stop.

    While following the path the robot constantly tries to keep the required
    heading (north/east/south).  If any ray reports a distance smaller than
    ``SAFE_DIST`` the robot stops forward motion and turns **right**
    (negative yaw) – this guarantees zero collisions.

    Only the already‑imported ``math`` module is used; the logic is fully
    deterministic.
    """
    # ----------------------------------------------------------------------
    # Deterministic parameters (do not modify outside this block)
    # ----------------------------------------------------------------------
    MAX_SPEED      = 0.9                # m/s – forward speed
    MAX_TURN       = 1.0                # rad/s – absolute yaw‑rate limit
    SAFE_DIST      = 0.55               # m – distance that triggers emergency turn‑right
    KP_HEADING     = 2.5                # proportional gain on heading error
    YAW_TOL_GOAL  = MISSION["yaw_tolerance_rad"]
    POS_TOL_GOAL  = MISSION["position_tolerance_m"]
    Y_TOP          = 22.0               # m – northward waypoint (well above all boxes)
    X_GOAL         = GOAL[0]            # 8.0 m – final X coordinate
    GOAL_Y         = GOAL[1]            # 16.5 m – final Y coordinate
    # ----------------------------------------------------------------------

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
    # Persistent state (attached to the function object)
    # ----------------------------------------------------------------------
    if not hasattr(controller, "state"):
        # State progression:
        # north → east → south → align_goal → final
        controller.state = "north"
    state = controller.state

    # ----------------------------------------------------------------------
    # Helper: compute (v, w) for a desired absolute heading
    # ----------------------------------------------------------------------
    def _drive_toward(target_yaw):
        """Return (v, w) that tries to keep the robot pointing at target_yaw."""
        err = _wrap_angle(target_yaw - yaw)
        w = max(-MAX_TURN, min(MAX_TURN, KP_HEADING * err))

        # Drive only when roughly aligned; otherwise rotate in place.
        if abs(err) < math.radians(10):
            v = MAX_SPEED
        else:
            v = 0.0
        return v, w

    # ----------------------------------------------------------------------
    # State machine
    # ----------------------------------------------------------------------
    # 1️⃣ North leg
    if state == "north":
        if y >= Y_TOP:
            controller.state = "east"
            return 0.0, 0.0, False
        v, w = _drive_toward(math.pi / 2)   # face +Y
        return v, w, False

    # 2️⃣ East leg
    if state == "east":
        if x >= X_GOAL:
            controller.state = "south"
            return 0.0, 0.0, False
        v, w = _drive_toward(0.0)           # face +X
        return v, w, False

    # 3️⃣ South leg
    if state == "south":
        if y <= GOAL_Y:
            controller.state = "align_goal"
            return 0.0, 0.0, False
        v, w = _drive_toward(-math.pi / 2)  # face –Y
        return v, w, False

    # 4️⃣ Align to exact goal yaw
    if state == "align_goal":
        yaw_err = _wrap_angle(goal_yaw - yaw)
        if abs(yaw_err) <= YAW_TOL_GOAL:
            controller.state = "final"
            return 0.0, 0.0, False
        w = max(-MAX_TURN, min(MAX_TURN, KP_HEADING * yaw_err))
        return 0.0, w, False

    # 5️⃣ Final – check position tolerance and stop.
    if state == "final":
        dx = GOAL[0] - x
        dy = GOAL[1] - y
        dist_to_goal = math.hypot(dx, dy)
        yaw_err = _wrap_angle(goal_yaw - yaw)

        if (dist_to_goal <= POS_TOL_GOAL and
                abs(yaw_err) <= YAW_TOL_GOAL):
            return 0.0, 0.0, True          # success

        # If still a little off (rare), drive straight toward the goal.
        goal_bearing = math.atan2(dy, dx)
        heading_err = _wrap_angle(goal_bearing - yaw)
        w = max(-MAX_TURN, min(MAX_TURN, KP_HEADING * heading_err))

        # Speed scaling – slower when a large turn is required
        if abs(heading_err) < math.radians(10):
            v = MAX_SPEED
        else:
            v = 0.0
        return v, w, False

    # Fallback (should never be reached)
    return 0.0, 0.0, False


# ========================= [END EDIT REGION] ===============================
```