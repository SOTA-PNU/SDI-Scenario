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
    Simple “go‑to‑goal + front‑obstacle avoidance” controller.

    * Drive toward the goal with a proportional heading controller.
    * If any ray in a ±30° front cone reports a distance < SAFE_DIST,
      stop forward motion and rotate away from the obstacle (choose the side
      with the larger clearance).
    * Declare success when both position and yaw are inside the tolerances
      defined in ``MISSION``.
    """
    # ----------------------------------------------------------------------
    # Parameters (tuned for the arena, but remain deterministic)
    # ----------------------------------------------------------------------
    MAX_SPEED = 1.2               # m/s
    MAX_TURN = 1.0                # rad/s  (used for both avoidance and heading)
    SAFE_DIST = 0.8               # m – start avoiding when something this close ahead
    KP_HEADING = 2.0              # proportional gain on heading error
    # ----------------------------------------------------------------------

    # unpack current pose and goal
    x, y, yaw = pose
    goal_x, goal_y, goal_yaw = GOAL

    # ----- distance & heading to goal ---------------------------------------
    dx = goal_x - x
    dy = goal_y - y
    dist_to_goal = math.hypot(dx, dy)
    goal_bearing = math.atan2(dy, dx)                 # absolute bearing
    heading_error = _wrap_angle(goal_bearing - yaw)   # error relative to robot heading

    # ----- success test -------------------------------------------------------
    if (dist_to_goal <= MISSION["position_tolerance_m"] and
            abs(_wrap_angle(goal_yaw - yaw)) <= MISSION["yaw_tolerance_rad"]):
        return 0.0, 0.0, True

    # ----- ray‑cast scan ------------------------------------------------------
    scans = env.raycast_scan()          # [(bearing, distance), ...]

    # helper to get the minimum distance inside a bearing interval
    def _min_dist_in_range(min_bearing, max_bearing):
        dists = [d for b, d in scans if min_bearing <= b <= max_bearing]
        return min(dists) if dists else 6.0   # 6.0 == max_range (no hit)

    # front cone ±30°
    front_min = _min_dist_in_range(-math.radians(30), math.radians(30))

    # ----------------------------------------------------------------------
    # Obstacle avoidance decision
    # ----------------------------------------------------------------------
    if front_min < SAFE_DIST:
        # obstacle too close in front → turn in place
        # compare clearance on left (30° … 90°) vs right (‑90° … ‑30°)
        left_min = _min_dist_in_range(math.radians(30), math.radians(90))
        right_min = _min_dist_in_range(-math.radians(90), -math.radians(30))

        # turn toward the side with larger clearance
        w = MAX_TURN if left_min > right_min else -MAX_TURN
        v = 0.0                     # stop while rotating
    else:
        # No immediate obstacle → head toward the goal
        # Reduce speed when we need to turn sharply
        speed_factor = max(0.0, 1.0 - abs(heading_error) / (math.pi / 2))
        v = MAX_SPEED * speed_factor

        # Proportional yaw rate, limited to MAX_TURN
        w = max(-MAX_TURN, min(MAX_TURN, KP_HEADING * heading_error))

        # If we are already well aligned, push to full speed
        if abs(heading_error) < math.radians(10):
            v = MAX_SPEED

    # never command reverse motion
    v = max(0.0, v)

    return v, w, False


# ========================= [END EDIT REGION] ===============================
```