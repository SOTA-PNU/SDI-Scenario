```python
# [EDIT REGION] mission controller - modify ONLY this block
# ===========================================================================

# ---- persistent simple state ------------------------------------------------
# These globals survive across controller invocations.
_mode      = "go"      # "go" = drive toward goal, "turn" = rotate in place
_turn_dir  = 1         # 1 → turn left, -1 → turn right (initial guess)


def controller(t, pose, env):
    """
    Minimal bug‑style controller (Track B).

    * Only the forward 180° ray‑cast sensor (`env.raycast_scan`) is used.
    * While the sector directly ahead is clear beyond SAFE_FRONT the robot
      drives forward, steering proportionally toward the goal.
    * When an obstacle is detected within SAFE_FRONT the robot switches to
      “turn” mode and rotates in place (initially left).  It stays in turn mode
      until the forward sector becomes clear again, then resumes “go” mode.
    * If the robot has been turning for a long time without the front clearing
      the turn direction is flipped – this helps escape dead‑ends.
    * An emergency stop is performed if any beam reports a distance below
      STOP_DIST (collision‑imminent).  The harness will abort after a few
      seconds, but we keep the robot still.
    * The mission ends (`done=True`) when the robot is inside the position
      tolerance **and** its yaw error is within the yaw tolerance.
    """
    # ----------------------------------------------------------------------
    # unpack pose and goal
    # ----------------------------------------------------------------------
    global _mode, _turn_dir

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
    scans = env.raycast_scan()               # list of (bearing, distance)

    # ----------------------------------------------------------------------
    # parameters (chosen for safety and robustness)
    # ----------------------------------------------------------------------
    MAX_SPEED      = 0.55   # m/s – modest forward speed
    MAX_TURN_RATE  = 1.0    # rad/s
    SAFE_FRONT     = 0.85   # meters – must be clear ahead to drive forward
    STOP_DIST      = 0.15   # meters – immediate stop if anything this close
    FRONT_ANGLE    = math.radians(30)   # ±30° front cone for the “clear” test
    TURN_TIMEOUT   = 180    # steps (~3 s) before we flip turn direction

    # ----------------------------------------------------------------------
    # emergency stop if any beam is too close
    # ----------------------------------------------------------------------
    if any(dist < STOP_DIST for _, dist in scans):
        return 0.0, 0.0, False   # stay still; harness will abort after a few seconds

    # ----------------------------------------------------------------------
    # analyse the forward sector
    # ----------------------------------------------------------------------
    front_distances = [dist for bearing, dist in scans if abs(bearing) <= FRONT_ANGLE]
    min_front = min(front_distances) if front_distances else 6.0

    # ----------------------------------------------------------------------
    # decide what to do
    # ----------------------------------------------------------------------
    if _mode == "go":
        if min_front < SAFE_FRONT:
            # obstacle too close → switch to turn mode
            _mode = "turn"
            _turn_steps = 0
        else:
            # ---- GO MODE : drive toward goal --------------------------------
            # speed scales with how far the nearest front obstacle is
            speed_factor = min(1.0, min_front / 2.0)   # 0..1
            v = MAX_SPEED * speed_factor

            # heading toward goal (proportional controller)
            desired_heading = math.atan2(dy, dx)
            heading_error = wrap_angle(desired_heading - yaw)
            w = max(-MAX_TURN_RATE, min(MAX_TURN_RATE, 1.5 * heading_error))

            # extra slowdown when we are close to the goal for a smoother stop
            if dist_to_goal < 2.0:
                v *= dist_to_goal / 2.0

            # clamp
            v = max(0.0, min(MAX_SPEED, v))
            w = max(-MAX_TURN_RATE, min(MAX_TURN_RATE, w))
            return v, w, False

    # ----------------------------------------------------------------------
    # TURN MODE : rotate in place until front clears
    # ----------------------------------------------------------------------
    # we are either already in turn mode or just entered it above
    _mode = "turn"
    # count steps in this turn episode (store in a hidden attribute of the function)
    if not hasattr(controller, "_turn_steps"):
        controller._turn_steps = 0
    controller._turn_steps += 1

    # rotate
    v = 0.0
    w = _turn_dir * MAX_TURN_RATE

    # if front becomes clear, go back to GO mode
    if min_front >= SAFE_FRONT:
        _mode = "go"
        controller._turn_steps = 0
    elif controller._turn_steps > TURN_TIMEOUT:
        # we have been turning for a while without success → flip direction
        _turn_dir = -_turn_dir
        controller._turn_steps = 0

    # clamp turn rate
    w = max(-MAX_TURN_RATE, min(MAX_TURN_RATE, w))

    return v, w, False


# ========================= [END EDIT REGION] ===============================
```