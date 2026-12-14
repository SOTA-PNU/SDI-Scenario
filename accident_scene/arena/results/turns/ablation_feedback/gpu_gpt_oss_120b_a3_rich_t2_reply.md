```python
# [EDIT REGION] mission controller - modify ONLY this block
# ===========================================================================


def controller(t, pose, env):
    """
    Deterministic reactive controller.

    Strategy
    --------
    * Compute a vector that points toward the goal (attractive component).
    * Add repulsive vectors for every ray‑cast hit that lies inside a
      configurable safety distance.  Each repulsive vector points **away**
      from the obstacle and its magnitude grows the closer the obstacle is.
    * The sum of all vectors yields a desired heading.
    * Convert the heading error into an angular velocity (P‑controller) and
      scale the forward speed by:
        – how well we are aligned with the desired heading,
        – distance to the goal (slow down near the goal),
        – proximity of the nearest obstacle (stop if too close).
    * Declare success when both position and yaw are inside the tolerances
      defined in ``MISSION``.
    """
    # ----------------------------------------------------------------------
    # unpack pose and goal
    # ----------------------------------------------------------------------
    x, y, yaw = pose
    goal_x, goal_y, goal_yaw = GOAL

    # ----------------------------------------------------------------------
    # geometric helpers
    # ----------------------------------------------------------------------
    def wrap_angle(a):
        """Wrap angle to [-π, π]."""
        return (a + math.pi) % (2 * math.pi) - math.pi

    # ----------------------------------------------------------------------
    # parameters (tuned for the arena)
    # ----------------------------------------------------------------------
    MAX_SPEED = 1.0                # m/s
    MAX_ANGULAR = 1.0              # rad/s
    KP_ANGLE = 2.0                 # proportional gain for heading error
    SAFETY_DIST = 1.2              # m – distance at which obstacles start to push us away
    CLOSE_DIST = 0.4               # m – distance at which we stop forward motion
    GOAL_SLOW_DIST = 1.0           # m – start slowing down when this close to goal
    REPULSE_GAIN = 3.0             # strength of repulsive vectors

    # ----------------------------------------------------------------------
    # goal attractive vector (world frame)
    # ----------------------------------------------------------------------
    dx = goal_x - x
    dy = goal_y - y
    distance_to_goal = math.hypot(dx, dy)
    goal_angle = math.atan2(dy, dx)          # world heading toward the goal
    # attractive unit vector expressed in robot‑relative coordinates
    # (rotate world vector into robot frame)
    att_x = math.cos(wrap_angle(goal_angle - yaw))
    att_y = math.sin(wrap_angle(goal_angle - yaw))

    # ----------------------------------------------------------------------
    # repulsive vectors from ray‑cast data
    # ----------------------------------------------------------------------
    scans = env.raycast_scan()               # [(bearing, distance), ...]
    rep_x, rep_y = 0.0, 0.0
    min_dist = 6.0                           # track closest obstacle overall
    for bearing, dist in scans:
        # ignore max‑range readings (no hit)
        if dist >= 6.0:
            continue
        # keep the closest distance for later speed limiting
        if dist < min_dist:
            min_dist = dist

        # only consider obstacles inside the safety distance
        if dist < SAFETY_DIST:
            # direction *away* from the obstacle (bearing + π)
            away_angle = wrap_angle(bearing + math.pi)
            # weight grows as distance shrinks
            w = REPULSE_GAIN * (SAFETY_DIST - dist) / SAFETY_DIST
            rep_x += w * math.cos(away_angle)
            rep_y += w * math.sin(away_angle)

    # ----------------------------------------------------------------------
    # combine attractive and repulsive vectors
    # ----------------------------------------------------------------------
    # If there is any repulsion, mix it with the attraction; otherwise use only
    # the attractive component.
    if rep_x != 0.0 or rep_y != 0.0:
        comb_x = att_x + rep_x
        comb_y = att_y + rep_y
    else:
        comb_x, comb_y = att_x, att_y

    # Desired heading in robot frame
    desired_heading = math.atan2(comb_y, comb_x)   # 0 = straight ahead
    angle_error = wrap_angle(desired_heading)      # robot heading is 0 in its own frame

    # ----------------------------------------------------------------------
    # angular command (P‑controller, clamped)
    # ----------------------------------------------------------------------
    w = max(-MAX_ANGULAR, min(MAX_ANGULAR, KP_ANGLE * angle_error))

    # ----------------------------------------------------------------------
    # forward speed command
    # ----------------------------------------------------------------------
    # Base speed reduced when we need to turn sharply
    alignment_factor = max(0.0, 1.0 - abs(angle_error) / (math.pi / 2))
    v = MAX_SPEED * alignment_factor

    # Slow down when we are near the goal
    if distance_to_goal < GOAL_SLOW_DIST:
        v *= distance_to_goal / GOAL_SLOW_DIST

    # If an obstacle is very close, stop forward motion to avoid collision
    if min_dist < CLOSE_DIST:
        v = 0.0

    # ----------------------------------------------------------------------
    # mission completion test
    # ----------------------------------------------------------------------
    done = False
    if (distance_to_goal <= MISSION["position_tolerance_m"] and
            abs(wrap_angle(yaw - goal_yaw)) <= MISSION["yaw_tolerance_rad"]):
        v = 0.0
        w = 0.0
        done = True

    return v, w, done


# ========================= [END EDIT REGION] ===============================
```