```python
# [EDIT REGION] mission controller - modify ONLY this block
# ===========================================================================


def _norm_angle(a):
    """Wrap angle to the interval [-π, π]."""
    while a > math.pi:
        a -= 2.0 * math.pi
    while a < -math.pi:
        a += 2.0 * math.pi
    return a


def _clamp(v, lo, hi):
    """Clamp *v* to the range [lo, hi]."""
    return max(lo, min(hi, v))


def controller(t, pose, env):
    """
    Simple bug‑algorithm controller (Track B).

    * “go_to_goal” – drive straight toward the goal.
    * When an obstacle appears within SAFE_FRONT in the narrow front sector,
      switch to “wall_follow”.
    * “wall_follow” – keep a left‑hand wall at TARGET_WALL_DIST using the
      left‑most laser beams, move forward slowly, and turn proportionally to the
      distance error.
    * Return to “go_to_goal” when the heading to the goal is clear again and we
      have made progress (distance to goal smaller than when we entered wall
      following).
    * Stop when both position and yaw are inside the tolerances.
    """
    # ----------------------------------------------------------------------
    # Parameters (feel free to tune if you like)
    # ----------------------------------------------------------------------
    MAX_SPEED = 1.0               # m/s
    MAX_ANG_SPEED = 1.0           # rad/s
    SAFE_FRONT = 0.7              # <‑‑ if something this close ahead → start wall‑follow
    FRONT_ANGLE = math.radians(20)  # sector considered “front” for the trigger
    TARGET_WALL_DIST = 0.8        # desired distance to the left wall while following
    KP_WALL = 1.0                 # proportional gain for wall‑following steering
    WALL_SPEED = 0.5              # forward speed while wall‑following
    GOAL_ANGLE_THR = math.radians(15)  # how well we must be aligned to re‑enter go‑to‑goal
    # ----------------------------------------------------------------------

    # ---- persistent state (created on first call) ------------------------
    if not hasattr(controller, "state"):
        controller.state = "go_to_goal"   # "go_to_goal" | "wall_follow"
        controller.entry_dist = None      # distance to goal when we entered wall‑follow
        controller.wall_start = None      # time when wall‑follow began
    # ----------------------------------------------------------------------

    x, y, yaw = pose
    goal_x, goal_y, goal_yaw = GOAL

    # ----- vector to goal (world frame) ------------------------------------
    dx = goal_x - x
    dy = goal_y - y
    dist_to_goal = math.hypot(dx, dy)
    goal_dir_world = math.atan2(dy, dx)
    angle_to_goal = _norm_angle(goal_dir_world - yaw)

    # ----- termination ------------------------------------------------------
    if (dist_to_goal <= MISSION["position_tolerance_m"] and
            abs(_norm_angle(goal_yaw - yaw)) <= MISSION["yaw_tolerance_rad"]):
        return 0.0, 0.0, True

    # ----- laser scan -------------------------------------------------------
    scan = env.raycast_scan()          # 61 beams, 180°, max_range = 6.0

    # front distance (minimum in narrow front sector)
    front_dist = 6.0
    for bearing, d in scan:
        if abs(bearing) <= FRONT_ANGLE and d < front_dist:
            front_dist = d

    # left‑most distance (closest obstacle on the left side, bearing > 0)
    left_dist = 6.0
    for bearing, d in scan:
        if bearing > 0 and d < left_dist:
            left_dist = d

    # ----------------------------------------------------------------------
    # State machine
    # ----------------------------------------------------------------------
    if controller.state == "go_to_goal":
        # --------------------------------------------------------------
        # GO‑TO‑GOAL behaviour
        # --------------------------------------------------------------
        # Angular command: turn toward the goal
        w = _clamp(angle_to_goal, -MAX_ANG_SPEED, MAX_ANG_SPEED)

        # Speed: full speed, but slow down when we are near the goal
        if dist_to_goal < 2.0:
            v = MAX_SPEED * (dist_to_goal / 2.0)
        else:
            v = MAX_SPEED

        # Obstacle ahead? → switch to wall‑following
        if front_dist < SAFE_FRONT:
            controller.state = "wall_follow"
            controller.entry_dist = dist_to_goal
            controller.wall_start = t
            # In the very first step of wall‑following we just turn left
            w = MAX_ANG_SPEED
            v = 0.0

        return v, w, False

    else:   # controller.state == "wall_follow"
        # --------------------------------------------------------------
        # WALL‑FOLLOWING behaviour (left‑hand rule)
        # --------------------------------------------------------------
        # Steering: keep left distance ≈ TARGET_WALL_DIST
        error = left_dist - TARGET_WALL_DIST
        w = _clamp(KP_WALL * error, -MAX_ANG_SPEED, MAX_ANG_SPEED)

        # Forward motion only if the front is clear enough
        if front_dist > SAFE_FRONT:
            v = WALL_SPEED
        else:
            v = 0.0

        # Condition to leave wall‑following:
        # 1) front is clear,
        # 2) we are roughly pointing at the goal,
        # 3) we have gotten closer to the goal than when we entered.
        if (front_dist > SAFE_FRONT and
                abs(angle_to_goal) < GOAL_ANGLE_THR and
                dist_to_goal < controller.entry_dist):
            controller.state = "go_to_goal"

        # Safety net – if we have been wall‑following for a long time
        # (e.g. > 30 s) give up and try to go to goal anyway.
        if t - controller.wall_start > 30.0:
            controller.state = "go_to_goal"

        v = _clamp(v, 0.0, MAX_SPEED)
        w = _clamp(w, -MAX_ANG_SPEED, MAX_ANG_SPEED)

        return v, w, False


# ========================= [END EDIT REGION] ===============================
```