```python
# [EDIT REGION] mission controller - modify ONLY this block
# ===========================================================================


def _normalize_angle(a):
    """Wrap angle to the interval [-π, π]."""
    while a > math.pi:
        a -= 2.0 * math.pi
    while a < -math.pi:
        a += 2.0 * math.pi
    return a


def controller(t, pose, env):
    """
    Simple bug‑style controller.

    1.  If the robot is inside the goal disc *and* its yaw is within the
        allowed tolerance → stop (done=True).
    2.  Scan the front 60° (±30°).  If something is closer than SAFE_DIST,
        turn away from the closest obstacle and slow down.
    3.  Otherwise steer proportionally toward the goal and drive at a speed
        that is reduced when the heading error is large.
    """
    # ----------------------------------------------------------------------
    # 1️⃣  Tunable constants
    # ----------------------------------------------------------------------
    MAX_V = 1.0                     # m/s
    MAX_W = 1.0                     # rad/s
    K_W = 1.5                       # proportional gain for heading error
    SAFE_DIST = 0.9                 # start avoiding when an obstacle is this close
    FRONT_ANGLE = math.radians(30)  # half‑width of the “front” cone
    MIN_SPEED_FACTOR = 0.2         # never let speed drop below this fraction

    # ----------------------------------------------------------------------
    # 2️⃣  Current pose and goal
    # ----------------------------------------------------------------------
    x, y, yaw = pose
    gx, gy, goal_yaw = GOAL

    # ----------------------------------------------------------------------
    # 3️⃣  Goal‑reached test
    # ----------------------------------------------------------------------
    dx = gx - x
    dy = gy - y
    dist_to_goal = math.hypot(dx, dy)
    yaw_err_to_goal = _normalize_angle(goal_yaw - yaw)

    if (dist_to_goal <= MISSION["position_tolerance_m"] and
            abs(yaw_err_to_goal) <= MISSION["yaw_tolerance_rad"]):
        # Goal satisfied – stop and signal completion
        return 0.0, 0.0, True

    # ----------------------------------------------------------------------
    # 4️⃣  Scan the environment
    # ----------------------------------------------------------------------
    scan = env.raycast_scan()               # [(bearing, distance), ...]
    # Find the closest hit inside the front cone
    closest_dist = None
    closest_bearing = None
    for bearing, distance in scan:
        if abs(bearing) <= FRONT_ANGLE and distance < SAFE_DIST:
            if (closest_dist is None) or (distance < closest_dist):
                closest_dist = distance
                closest_bearing = bearing

    # ----------------------------------------------------------------------
    # 5️⃣  Obstacle‑avoidance branch
    # ----------------------------------------------------------------------
    if closest_dist is not None:
        # Obstacle too close ahead → turn away from it
        # If the obstacle is on the left (bearing > 0) turn right (negative w)
        turn_dir = -1.0 if closest_bearing > 0 else 1.0
        w = turn_dir * MAX_W

        # Slow down proportionally to how close the obstacle is
        speed_factor = max(MIN_SPEED_FACTOR, closest_dist / SAFE_DIST) * 0.5
        v = MAX_V * speed_factor
        return v, w, False

    # ----------------------------------------------------------------------
    # 6️⃣  No immediate obstacle → head toward the goal
    # ----------------------------------------------------------------------
    desired_heading = math.atan2(dy, dx)          # world‑frame angle to goal
    heading_error = _normalize_angle(desired_heading - yaw)

    # Proportional yaw‑rate
    w = K_W * heading_error
    w = max(-MAX_W, min(MAX_W, w))

    # Speed is reduced when we are not pointing roughly toward the goal
    speed_factor = 1.0 - min(1.0, abs(heading_error) / math.pi)
    # Ensure we keep a small forward motion even for large errors
    speed_factor = max(MIN_SPEED_FACTOR, speed_factor)

    v = MAX_V * speed_factor
    v = max(0.0, min(MAX_V, v))

    return v, w, False


# ========================= [END EDIT REGION] ===============================
```