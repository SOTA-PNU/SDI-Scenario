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

    * Attractive force → goal (unit vector in robot frame, scaled by
      ATTRACTION_GAIN).
    * Repulsive force → every ray‑fan hit that is closer than SAFE_DIST.
      The repulsion grows the nearer the obstacle is.
    * The sum of the two vectors gives a desired heading in the robot frame.
      From that we compute a proportional yaw‑rate and a forward speed that
      is reduced when we are not pointing toward the goal or when an obstacle
      is close.

    The robot stops once it is inside the goal disc and its yaw is within the
    allowed tolerance.
    """
    # ----------------------------------------------------------------------
    # 1️⃣  Tunable constants
    # ----------------------------------------------------------------------
    MAX_V = 1.0                     # m/s
    MAX_W = 1.0                     # rad/s
    K_W = 2.0                       # proportional gain for heading error
    SAFE_DIST = 1.5                 # start repelling when an obstacle is this close
    ATTRACTION_GAIN = 1.0           # weight of the goal vector
    REPULSION_GAIN = 4.0            # weight of repulsive vectors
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
    # 4️⃣  Attractive vector (goal) expressed in robot‑frame coordinates
    # ----------------------------------------------------------------------
    # Rotate world‑frame delta into robot frame
    c = math.cos(-yaw)
    s = math.sin(-yaw)
    fx = c * dx - s * dy   # forward component (robot x)
    fy = s * dx + c * dy   # left component    (robot y)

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
            # Influence grows linearly as we approach the obstacle
            influence = (SAFE_DIST - dist) / SAFE_DIST
            rep_x += math.cos(away_angle) * influence * REPULSION_GAIN
            rep_y += math.sin(away_angle) * influence * REPULSION_GAIN

    # ----------------------------------------------------------------------
    # 6️⃣  Combine attractive and repulsive contributions
    # ----------------------------------------------------------------------
    total_x = attr_x + rep_x
    total_y = attr_y + rep_y

    # If the resultant vector is almost zero (e.g., perfectly balanced)
    # fall back to pure goal attraction to keep moving.
    if math.hypot(total_x, total_y) < 1e-3:
        total_x, total_y = attr_x, attr_y

    # Desired heading in robot frame (0 = straight ahead)
    desired_heading = math.atan2(total_y, total_x)

    # ----------------------------------------------------------------------
    # 7️⃣  Yaw‑rate command (proportional)
    # ----------------------------------------------------------------------
    w = K_W * desired_heading
    w = max(-MAX_W, min(MAX_W, w))

    # ----------------------------------------------------------------------
    # 8️⃣  Forward speed command
    # ----------------------------------------------------------------------
    # Base speed is reduced when we are not pointing toward the goal.
    # The factor (1 - |desired_heading|/π) is 1 when heading is 0 and 0 when
    # heading points directly backwards.
    speed_factor = 1.0 - min(1.0, abs(desired_heading) / math.pi)

    # Further reduce speed if an obstacle is close.
    if closest_dist is not None:
        speed_factor *= max(MIN_SPEED_FACTOR, closest_dist / SAFE_DIST)

    # Ensure a minimal forward motion when we are roughly aligned.
    speed_factor = max(MIN_SPEED_FACTOR, speed_factor)

    v = MAX_V * speed_factor
    v = max(0.0, min(MAX_V, v))

    # ----------------------------------------------------------------------
    # 9️⃣  Return command tuple
    # ----------------------------------------------------------------------
    return v, w, False


# ========================= [END EDIT REGION] ===============================
```