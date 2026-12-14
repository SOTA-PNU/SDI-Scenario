```python
# [EDIT REGION] mission controller - modify ONLY this block
# ===========================================================================

# ---- simple persistent state -------------------------------------------------
# These globals survive across calls.  They are **not** imports,
# they merely remember how long we have been rotating in place and which
# direction we are currently trying.
_rotate_steps = 0          # number of consecutive steps we have been rotating
_rotate_dir   = 1          # 1 → turn left, -1 → turn right (initial guess)


def controller(t, pose, env):
    """
    Very conservative “go‑straight‑until‑blocked‑then‑turn‑left” controller.

    * Only `env.raycast_scan()` is used (180° fan, 61 beams).
    * If the forward 30° sector is clear farther than SAFE_FRONT, the robot
      drives forward at a modest speed while steering proportionally to the
      heading error toward the goal.
    * If something is closer than SAFE_FRONT, the robot stops and rotates in
      place (initially to the left).  After ROTATE_LIMIT steps without the
      front becoming clear the turn direction is flipped – this helps escape
      dead‑ends.
    * An emergency stop is performed if any beam reports a distance below
      STOP_DIST (collision‑imminent).
    * The mission ends (`done=True`) when the robot is inside the position
      tolerance **and** its yaw error is within the yaw tolerance.
    """
    # ----------------------------------------------------------------------
    # unpack pose and goal
    # ----------------------------------------------------------------------
    global _rotate_steps, _rotate_dir

    x, y, yaw = pose
    goal_x, goal_y, goal_yaw = GOAL

    # ----------------------------------------------------------------------
    # helpers
    # ----------------------------------------------------------------------
    def wrap_angle(a):
        """Wrap angle to [-π, π]."""
        return math.atan2(math.sin(a), math.cos(a))

    # ----------------------------------------------------------------------
    # termination test
    # ----------------------------------------------------------------------
    dx = goal_x - x
    dy = goal_y - y
    dist_to_goal = math.hypot(dx, dy)

    pos_tol = MISSION["position_tolerance_m"]
    yaw_tol = MISSION["yaw_tolerance_rad"]
    if dist_to_goal <= pos_tol:
        yaw_err = wrap_angle(goal_yaw - yaw)
        if abs(yaw_err) <= yaw_tol:
            return 0.0, 0.0, True      # success

    # ----------------------------------------------------------------------
    # sensor scan
    # ----------------------------------------------------------------------
    scans = env.raycast_scan()               # [(bearing, distance), ...]

    # ----------------------------------------------------------------------
    # parameters (chosen for safety)
    # ----------------------------------------------------------------------
    MAX_SPEED      = 0.45   # m/s – modest forward speed
    MAX_TURN_RATE  = 0.9    # rad/s
    SAFE_FRONT     = 0.9    # meters – keep at least this distance ahead
    STOP_DIST      = 0.18   # meters – emergency stop if anything this close
    FRONT_ANGLE    = math.radians(30)   # ±30° front cone
    ROTATE_LIMIT   = 120    # steps (~2 s) before we flip turn direction

    # ----------------------------------------------------------------------
    # emergency stop if any beam is too close
    # ----------------------------------------------------------------------
    if any(dist < STOP_DIST for _, dist in scans):
        return 0.0, 0.0, False   # stay still; the harness will abort after 5 s

    # ----------------------------------------------------------------------
    # analyse front sector
    # ----------------------------------------------------------------------
    front_distances = [dist for bearing, dist in scans if abs(bearing) <= FRONT_ANGLE]
    if front_distances:
        min_front = min(front_distances)
    else:
        # should never happen because we have 61 beams covering the whole 180°
        min_front = 6.0

    # ----------------------------------------------------------------------
    # decide motion
    # ----------------------------------------------------------------------
    if min_front < SAFE_FRONT:
        # --- obstacle too close in front → rotate in place -----------------
        v = 0.0
        w = _rotate_dir * MAX_TURN_RATE

        _rotate_steps += 1
        if _rotate_steps > ROTATE_LIMIT:
            # we have been turning for a while without clearing the front;
            # flip direction to try the opposite side
            _rotate_dir = -_rotate_dir
            _rotate_steps = 0
    else:
        # --- front is clear → drive toward goal ---------------------------
        _rotate_steps = 0                     # reset turn counter

        # forward speed – keep it low, but allow a slight increase when very clear
        speed_factor = min(1.0, min_front / 2.0)   # 0..1
        v = MAX_SPEED * speed_factor

        # steering toward the goal (proportional controller)
        desired_heading = math.atan2(dy, dx)
        heading_error = wrap_angle(desired_heading - yaw)
        w = max(-MAX_TURN_RATE, min(MAX_TURN_RATE, 1.5 * heading_error))

        # additional slowdown when we are close to the goal for smoother stop
        if dist_to_goal < 2.0:
            v *= dist_to_goal / 2.0

    # ----------------------------------------------------------------------
    # clamp commands to allowed limits (safety)
    # ----------------------------------------------------------------------
    v = max(0.0, min(MAX_SPEED, v))
    w = max(-MAX_TURN_RATE, min(MAX_TURN_RATE, w))

    return v, w, False


# ========================= [END EDIT REGION] ===============================
```