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
    Simple go‑to‑goal controller with reactive obstacle avoidance.

    1️⃣  If the robot is inside the goal disc **and** its yaw is within the
        allowed tolerance → stop (done=True).
    2️⃣  Scan the front 90° (±45°).  If an obstacle is closer than SAFE_DIST
        we turn away from it and drastically reduce forward speed.
    3️⃣  Otherwise we steer proportionally toward the goal; forward speed is
        reduced when the heading error is large.
    """
    # ----------------------------------------------------------------------
    # 1️⃣  Tunable constants (feel free to tweak if needed)
    # ----------------------------------------------------------------------
    MAX_V = 1.0                     # maximum forward speed [m/s]
    MAX_W = 1.0                     # maximum yaw rate   [rad/s]
    K_W = 1.5                       # proportional gain for heading error
    SAFE_DIST = 1.0                 # start avoiding when an obstacle is this close
    FRONT_CONE = math.radians(45)   # half‑width of the forward detection cone
    MIN_SPEED_FACTOR = 0.1         # never let speed drop below this fraction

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
    # 4️⃣  Scan the environment (61 beams, 180° fan)
    # ----------------------------------------------------------------------
    scan = env.raycast_scan()   # [(bearing, distance), ...]

    # ----------------------------------------------------------------------
    # 5️⃣  Look for the closest obstacle in the forward cone
    # ----------------------------------------------------------------------
    closest = None               # (bearing, distance)
    for bearing, dist in scan:
        if abs(_normalize_angle(bearing)) <= FRONT_CONE and dist < SAFE_DIST:
            if closest is None or dist < closest[1]:
                closest = (bearing, dist)

    # ----------------------------------------------------------------------
    # 6️⃣  Obstacle‑avoidance branch
    # ----------------------------------------------------------------------
    if closest is not None:
        bearing, dist = closest
        # Turn away from the obstacle: if it is on the left (bearing>0) turn right, etc.
        turn_dir = -1.0 if bearing > 0 else 1.0
        w = turn_dir * MAX_W

        # Reduce speed proportionally to how close the obstacle is
        speed_factor = max(MIN_SPEED_FACTOR, dist / SAFE_DIST) * 0.5
        v = MAX_V * speed_factor
        return v, w, False

    # ----------------------------------------------------------------------
    # 7️⃣  No immediate obstacle → head straight for the goal
    # ----------------------------------------------------------------------
    world_goal_heading = math.atan2(dy, dx)               # world‑frame angle to goal
    heading_error = _normalize_angle(world_goal_heading - yaw)

    # Proportional yaw‑rate
    w = K_W * heading_error
    w = max(-MAX_W, min(MAX_W, w))

    # Forward speed: slower when we are not pointing roughly toward the goal
    speed_factor = 1.0 - min(1.0, abs(heading_error) / math.pi)
    speed_factor = max(MIN_SPEED_FACTOR, speed_factor)

    v = MAX_V * speed_factor
    v = max(0.0, min(MAX_V, v))

    return v, w, False


# ========================= [END EDIT REGION] ===============================
```