```python
# [EDIT REGION] mission controller - modify ONLY this block
# ===========================================================================


def _wrap_angle(a):
    """Wrap angle to the interval [-π, π]."""
    return (a + math.pi) % (2 * math.pi) - math.pi


def controller(t, pose, env):
    """
    Vector‑field controller:
      * Attractive force pulls the robot toward the goal.
      * Repulsive forces push it away from any obstacle inside REPULSE_RANGE.
    The resultant direction is used to compute a proportional turn rate and a
    forward speed that is reduced when we are not facing the desired direction
    or when an obstacle is very close.

    Returns (v, w, done) as required by the harness.
    """
    # ----------------------------------------------------------------------
    # Tunable parameters – chosen to be safe yet fast enough for the arena.
    # ----------------------------------------------------------------------
    MAX_SPEED = 1.2            # m/s
    MAX_TURN = 1.0             # rad/s
    KP_ANGLE = 2.0             # proportional gain for heading error
    K_ATT = 1.0                # attraction gain (toward goal)
    K_REP = 0.9                # repulsion gain (away from obstacles)
    REPULSE_RANGE = 2.0        # m – only obstacles closer than this repel
    STOP_DIST = 0.35           # m – stop forward motion if something this close
    # ----------------------------------------------------------------------

    x, y, yaw = pose
    goal_x, goal_y, goal_yaw = GOAL

    # ---------- termination test -----------------------------------------
    dx = goal_x - x
    dy = goal_y - y
    dist_to_goal = math.hypot(dx, dy)
    if (dist_to_goal <= MISSION["position_tolerance_m"] and
            abs(_wrap_angle(goal_yaw - yaw)) <= MISSION["yaw_tolerance_rad"]):
        return 0.0, 0.0, True
    # ---------------------------------------------------------------------

    # ---------- sensor processing -----------------------------------------
    scans = env.raycast_scan()                     # [(bearing, distance), ...]
    # distance == max_range (6.0) means no hit
    min_front = 6.0
    for bearing, dist in scans:
        if abs(bearing) <= math.radians(30):       # forward 60° sector
            if dist < min_front:
                min_front = dist
    # ---------------------------------------------------------------------

    # ---------- attractive vector -----------------------------------------
    # Unit vector pointing from robot to goal (global frame)
    att_x = K_ATT * math.cos(math.atan2(dy, dx))
    att_y = K_ATT * math.sin(math.atan2(dy, dx))
    # ---------------------------------------------------------------------

    # ---------- repulsive vector -----------------------------------------
    rep_x, rep_y = 0.0, 0.0
    for bearing, dist in scans:
        if dist >= REPULSE_RANGE:          # ignore far obstacles
            continue
        # Global direction to the obstacle
        obs_angle = yaw + bearing
        # Unit vector from robot to obstacle
        ux = math.cos(obs_angle)
        uy = math.sin(obs_angle)
        # Repulsion magnitude grows the nearer the obstacle is
        # Simple linear law: stronger when dist is small, zero at REPULSE_RANGE
        mag = K_REP * (REPULSE_RANGE - dist) / max(dist, 0.01)
        # Push away (opposite direction)
        rep_x -= mag * ux
        rep_y -= mag * uy
    # ---------------------------------------------------------------------

    # ---------- combine forces --------------------------------------------
    tot_x = att_x + rep_x
    tot_y = att_y + rep_y

    # Desired heading from the resultant vector
    desired_angle = math.atan2(tot_y, tot_x)
    angle_error = _wrap_angle(desired_angle - yaw)

    # ---------- command generation ----------------------------------------
    # Yaw rate (proportional)
    w = max(-MAX_TURN, min(MAX_TURN, KP_ANGLE * angle_error))

    # Forward speed: base speed reduced by (a) how well we are aligned,
    # (b) proximity to goal, and (c) very close obstacles.
    # Cosine term makes speed drop when we need to turn sharply.
    align_factor = max(0.0, math.cos(angle_error))
    goal_factor = min(1.0, dist_to_goal / 5.0)          # ramp down near goal
    v = MAX_SPEED * align_factor * goal_factor

    # Hard stop if something is directly ahead and too close
    if min_front < STOP_DIST:
        v = 0.0

    return v, w, False


# ========================= [END EDIT REGION] ===============================
```