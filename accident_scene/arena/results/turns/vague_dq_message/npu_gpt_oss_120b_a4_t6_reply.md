```python
def _wrap_angle(a):
    """Wrap angle to [-π, π]."""
    while a > math.pi:
        a -= 2.0 * math.pi
    while a < -math.pi:
        a += 2.0 * math.pi
    return a


def controller(t, pose, env):
    """
    Straight‑line proportional controller with a minimal stop‑ahead avoidance.

    * Turn toward the goal with a proportional yaw controller.
    * Reduce forward speed when the heading error is large.
    * If an obstacle is detected within STOP_DIST in a forward cone,
      halt forward motion and turn away from the obstacle (full angular speed).
    * Declare success when both position and yaw are inside the tolerances.
    """
    # ------------------------------------------------------------------
    # Tunable parameters (kept deliberately simple for robustness)
    # ------------------------------------------------------------------
    MAX_SPEED = 1.0                # m/s
    MAX_ANG_SPEED = 1.0            # rad/s
    Kp_yaw = 1.5                   # proportional gain for heading error
    STOP_DIST = 0.6                # stop forward if obstacle < this (m)
    FORWARD_CONE = math.radians(30)   # +/- cone considered “forward”
    # ------------------------------------------------------------------

    x, y, yaw = pose
    goal_x, goal_y, goal_yaw = GOAL

    # ---------- Goal check ----------------------------------------------
    dx = goal_x - x
    dy = goal_y - y
    dist_to_goal = math.hypot(dx, dy)
    yaw_err_to_goal = _wrap_angle(goal_yaw - yaw)

    if (dist_to_goal <= MISSION["position_tolerance_m"] and
            abs(yaw_err_to_goal) <= MISSION["yaw_tolerance_rad"]):
        # Goal reached – stop and signal completion.
        return 0.0, 0.0, True

    # ---------- Heading toward goal ---------------------------------------
    desired_heading = math.atan2(dy, dx)
    heading_error = _wrap_angle(desired_heading - yaw)

    # Proportional angular command, clamped.
    w = max(-MAX_ANG_SPEED,
            min(MAX_ANG_SPEED, Kp_yaw * heading_error))

    # Forward speed scaled down when we need to turn sharply.
    speed_factor = max(0.0, 1.0 - min(1.0, abs(heading_error) / (math.pi / 2)))
    v = MAX_SPEED * speed_factor

    # ---------- Simple stop‑ahead avoidance -------------------------------
    scan = env.raycast_scan()
    closest_forward = None
    bearing_of_closest = 0.0

    for bearing, dist in scan:
        if abs(bearing) <= FORWARD_CONE:
            if (closest_forward is None) or (dist < closest_forward):
                closest_forward = dist
                bearing_of_closest = bearing

    if closest_forward is not None and closest_forward < STOP_DIST:
        # Too close to something ahead – stop and turn away.
        v = 0.0
        # Turn opposite to the obstacle bearing.
        turn_dir = -1.0 if bearing_of_closest > 0 else 1.0
        w = turn_dir * MAX_ANG_SPEED

    # ------------------------------------------------------------------
    return v, w, False
```