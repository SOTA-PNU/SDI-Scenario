```python
# [EDIT REGION] mission controller - modify ONLY this block
# ===========================================================================

# ---- simple persistent state -------------------------------------------------
_last_pos = None          # (x, y) of the previous step
_stuck_cnt = 0           # counts steps with negligible motion


def controller(t, pose, env):
    """
    Very conservative reactive controller (Track B).

    * Uses only `env.raycast_scan()` (180° fan, 61 beams).
    * If the forward 30° sector is clear beyond SAFE_FRONT the robot drives
      forward at a low speed while steering proportionally toward the goal.
    * If something is nearer than SAFE_FRONT the robot rotates in place,
      turning away from the nearest obstacle.
    * An emergency stop is issued when any beam reports a distance below
      STOP_DIST (collision‑imminent).  The harness will abort after a few
      seconds, but we keep the robot still.
    * When the robot appears stuck (no appreciable movement for ~1 s) it
      forces a turn in the opposite direction of the previous turn.
    * The mission ends (`done=True`) when the robot is inside the position
      tolerance **and** its yaw error is within the yaw tolerance.
    """
    # ----------------------------------------------------------------------
    # unpack pose and goal
    # ----------------------------------------------------------------------
    global _last_pos, _stuck_cnt

    x, y, yaw = pose
    goal_x, goal_y, goal_yaw = GOAL

    # ----------------------------------------------------------------------
    # helpers
    # ----------------------------------------------------------------------
    def wrap_angle(a):
        """Wrap angle to [-π, π]."""
        return math.atan2(math.sin(a), math.cos(a))

    def clamp(v, lo, hi):
        return max(lo, min(hi, v))

    # ----------------------------------------------------------------------
    # termination test (position + yaw)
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
    # safety / emergency stop
    # ----------------------------------------------------------------------
    STOP_DIST = 0.12                         # m – immediate stop if anything this close
    if any(dist < STOP_DIST for _, dist in scans):
        return 0.0, 0.0, False               # stay still; harness will abort shortly

    # ----------------------------------------------------------------------
    # parameters (chosen for extreme safety)
    # ----------------------------------------------------------------------
    MAX_SPEED      = 0.30   # m/s – very modest forward speed
    MAX_TURN_RATE  = 0.9    # rad/s
    SAFE_FRONT     = 0.80   # m – front must be clearer than this to drive forward
    FRONT_ANGLE    = math.radians(30)   # ±30° cone for the “clear ahead” test
    Kp_heading     = 2.0    # proportional gain for heading error
    Kp_avoid       = 1.2    # gain for turning away from nearest obstacle
    STUCK_DIST     = 0.04   # m – motion below this is considered “no move”
    STUCK_LIMIT    = 60     # steps (~1 s) before we force a turn

    # ----------------------------------------------------------------------
    # analyse front sector
    # ----------------------------------------------------------------------
    front_distances = [dist for bearing, dist in scans if abs(bearing) <= FRONT_ANGLE]
    min_front = min(front_distances) if front_distances else 6.0

    # ----------------------------------------------------------------------
    # find the closest obstacle overall (bearing, distance)
    # ----------------------------------------------------------------------
    bearing_closest, dist_closest = min(scans, key=lambda bd: bd[1])

    # ----------------------------------------------------------------------
    # stuck detection (based on displacement)
    # ----------------------------------------------------------------------
    if _last_pos is not None:
        moved = math.hypot(x - _last_pos[0], y - _last_pos[1])
        if moved < STUCK_DIST:
            _stuck_cnt += 1
        else:
            _stuck_cnt = 0
    _last_pos = (x, y)

    # ----------------------------------------------------------------------
    # decide motion
    # ----------------------------------------------------------------------
    if min_front >= SAFE_FRONT and _stuck_cnt < STUCK_LIMIT:
        # --------------------------------------------------------------
        # Front is clear and we are not stuck → drive toward goal
        # --------------------------------------------------------------
        desired_heading = math.atan2(dy, dx)
        heading_error = wrap_angle(desired_heading - yaw)

        # angular command (proportional)
        w = clamp(Kp_heading * heading_error, -MAX_TURN_RATE, MAX_TURN_RATE)

        # forward speed – scale with how far the nearest front obstacle is
        speed_factor = min(1.0, min_front / 2.0)   # 0 … 1
        v = MAX_SPEED * speed_factor

        # additional slowdown when we are close to the goal
        if dist_to_goal < 2.0:
            v *= dist_to_goal / 2.0

        v = clamp(v, 0.0, MAX_SPEED)
        return v, w, False
    else:
        # --------------------------------------------------------------
        # Obstacle ahead, we are stuck, or front not clear → rotate in place
        # --------------------------------------------------------------
        # Turn away from the nearest obstacle (bearing is relative to heading)
        # Positive bearing → obstacle on the left → turn right (negative w)
        # Negative bearing → obstacle on the right → turn left (positive w)
        w = clamp(-Kp_avoid * bearing_closest, -MAX_TURN_RATE, MAX_TURN_RATE)

        # If we have been stuck for a while, reverse turn direction
        if _stuck_cnt >= STUCK_LIMIT:
            w = -w

        v = 0.0
        return v, w, False


# ========================= [END EDIT REGION] ===============================
```