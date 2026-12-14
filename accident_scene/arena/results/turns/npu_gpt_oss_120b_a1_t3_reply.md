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
    Reactive potential‑field controller.

    * Attractive vector → goal (unit vector in robot frame, scaled by
      ATTRACTION_GAIN).
    * Repulsive vectors → every ray‑fan hit that is closer than SAFE_DIST.
      The repulsion grows the nearer the obstacle is.
    * The sum of the two vectors gives a desired heading in the robot frame.
      From that we compute a proportional yaw‑rate and a forward speed that
      is reduced when we are not pointing toward the goal or when an obstacle
      is close.

    The controller stops the robot once it is inside the goal disc and the
    yaw error is within the allowed tolerance.
    """
    # ----------------------------------------------------------------------
    # 1️⃣  Tunable constants
    # ----------------------------------------------------------------------
    MAX_V = 1.0                     # m/s
    MAX_W = 1.0                     # rad/s
    K_W = 1.5                       # proportional gain for heading error
    SAFE_DIST = 1.2                 # start repelling when an obstacle is this close
    ATTRACTION_GAIN = 1.0           # weight of the goal vector
    REPULSION_GAIN = 2.0            # weight of repulsive vectors
    MIN_SPEED_FACTOR = 0.15        # never let the speed drop below this fraction

    # ----------------------------------------------------------------------
    # 2️⃣  Current pose & goal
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
    # 4️⃣  Attractive vector (goal) expressed in robot‑frame coordinates
    # ----------------------------------------------------------------------
    # Rotate the world‑frame delta into the robot frame
    c = math.cos(-yaw)
    s = math.sin(-yaw)
    fx = c * dx - s * dy   # forward component (robot x)
    fy = s * dx + c * dy   # left component   (robot y)

    # Normalise (unless we are exactly on top of the goal)
    if fx == 0.0 and fy == 0.0:
        attr_x, attr_y = 0.0, 0.0
    else:
        norm = math.hypot(fx, fy)
        attr_x = (fx / norm) * ATTRACTION_GAIN
        attr_y = (fy / norm) * ATTRACTION_GAIN

    # ----------------------------------------------------------------------
    # 5️⃣  Repulsive vectors from the ray‑fan
    # ----------------------------------------------------------------------
    scan = env.raycast_scan()          # [(bearing, distance), ...]
    rep_x, rep_y = 0.0, 0.0
    closest_dist = None                # for speed scaling

    for bearing, dist in scan:
        if dist < SAFE_DIST:           # only consider close obstacles
            # Record the closest distance (used later for speed reduction)
            if (closest_dist is None) or (dist < closest_dist):
                closest_dist = dist

            # Direction opposite to the hit (bearing + π)
            away_angle = bearing + math.pi
            # Influence grows the nearer the obstacle is
            influence = (SAFE_DIST - dist) / SAFE_DIST
            rep_x += math.cos(away_angle) * influence * REPULSION_GAIN
            rep_y += math.sin(away_angle) * influence * REPULSION_GAIN

    # ----------------------------------------------------------------------
    # 6️⃣  Combine attractive and repulsive contributions
    # ----------------------------------------------------------------------
    total_x = attr_x + rep_x
    total_y = attr_y + rep_y

    # If the resulting vector points backwards (total_x < 0) we fall back to
    # a pure goal‑heading to avoid driving into obstacles.
    if total_x <= 0.0:
        # Desired heading = angle to goal expressed in robot frame
        desired_heading = math.atan2(fy, fx)
    else:
        desired_heading = math.atan2(total_y, total_x)   # robot‑frame angle

    # ----------------------------------------------------------------------
    # 7️⃣  Convert to world‑frame heading error (desired_heading is already
    #     relative to the robot's forward axis)
    # ----------------------------------------------------------------------
    heading_error = _normalize_angle(desired_heading)

    # ----------------------------------------------------------------------
    # 8️⃣  Yaw‑rate command (proportional)
    # ----------------------------------------------------------------------
    w = K_W * heading_error
    w = max(-MAX_W, min(MAX_W, w))

    # ----------------------------------------------------------------------
    # 9️⃣  Forward speed command
    # ----------------------------------------------------------------------
    # Base speed is reduced when we are not pointing toward the goal.
    # The factor (1 - |heading_error|/π) is 1 when heading_error == 0 and 0
    # when we are pointing exactly opposite.
    speed_factor = 1.0 - min(1.0, abs(heading_error) / math.pi)

    # Further reduce speed if an obstacle is close.
    if closest_dist is not None:
        # Scale linearly with distance, never below MIN_SPEED_FACTOR
        speed_factor *= max(MIN_SPEED_FACTOR, closest_dist / SAFE_DIST)

    v = MAX_V * speed_factor
    v = max(0.0, min(MAX_V, v))

    # ----------------------------------------------------------------------
    # 10️⃣ Return the command tuple
    # ----------------------------------------------------------------------
    return v, w, False


# ========================= [END EDIT REGION] ===============================
```