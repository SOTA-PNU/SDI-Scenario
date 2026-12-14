```python
# [EDIT REGION] mission controller - modify ONLY this block
# ===========================================================================


def _wrap_angle(a):
    """Wrap angle to the interval [-π, π]."""
    return (a + math.pi) % (2 * math.pi) - math.pi


def controller(t, pose, env):
    """
    Conservative potential‑field controller.

    * Attractive force pulls toward the goal.
    * Repulsive forces push away from any obstacle that is closer than
      REPULSE_RANGE (2 m).  The repulsion grows quickly when the obstacle is
      near.
    * Forward speed is heavily throttled when something is detected in the
      forward 60° sector; the robot will stop completely if an obstacle is
      closer than FRONT_STOP (0.6 m).
    * Yaw rate is a simple proportional controller on the heading error
      between the robot’s current yaw and the direction of the resultant
      force vector.

    Returns (v, w, done) as required by the harness.
    """
    # ----------------------------------------------------------------------
    # Tunable parameters – chosen conservatively to keep the robot safe.
    # ----------------------------------------------------------------------
    MAX_SPEED      = 0.8    # m/s – top forward speed
    MAX_TURN       = 0.8    # rad/s – absolute limit for angular speed
    KP_ANGLE       = 1.5    # proportional gain for heading error
    K_ATT          = 1.0    # attraction gain toward the goal
    K_REP          = 1.2    # repulsion gain from obstacles
    REPULSE_RANGE  = 2.0    # m – only obstacles nearer than this exert repulsion
    FRONT_ANGLE    = math.radians(30)   # half‑width of the forward sector
    FRONT_STOP     = 0.60   # m – stop forward motion if something this close ahead
    SAFE_FRONT     = 0.90   # m – start scaling speed when something is this close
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

    # ---------- sensor scan ------------------------------------------------
    scans = env.raycast_scan()                 # [(bearing, distance), ...]
    # distance == max_range (6.0) means “no hit”
    # ---------------------------------------------------------------------

    # ---------- attractive vector (global) --------------------------------
    att_angle = math.atan2(dy, dx)             # direction to goal (global)
    att_x = K_ATT * math.cos(att_angle)
    att_y = K_ATT * math.sin(att_angle)
    # ---------------------------------------------------------------------

    # ---------- repulsive vectors -----------------------------------------
    rep_x, rep_y = 0.0, 0.0
    for bearing, dist in scans:
        if dist >= REPULSE_RANGE:              # ignore far obstacles
            continue
        # Global direction to the obstacle
        obs_angle = yaw + bearing
        # Unit vector from robot to obstacle (global)
        ux = math.cos(obs_angle)
        uy = math.sin(obs_angle)
        # Repulsion magnitude – stronger the nearer the obstacle
        # Linear law that becomes zero at REPULSE_RANGE
        mag = K_REP * (REPULSE_RANGE - dist) / max(dist, 0.01)
        # Push away (opposite direction)
        rep_x -= mag * ux
        rep_y -= mag * uy
    # ---------------------------------------------------------------------

    # ---------- combine forces ---------------------------------------------
    tot_x = att_x + rep_x
    tot_y = att_y + rep_y

    # Desired heading from the resultant vector
    desired_angle = math.atan2(tot_y, tot_x)
    angle_error = _wrap_angle(desired_angle - yaw)

    # ---------- yaw rate command -----------------------------------------
    w = max(-MAX_TURN, min(MAX_TURN, KP_ANGLE * angle_error))
    # ---------------------------------------------------------------------

    # ---------- forward speed ---------------------------------------------
    # Base speed reduced when we need to turn sharply
    align_factor = max(0.0, math.cos(angle_error))

    # Slow down as we approach the goal (linear ramp)
    goal_factor = min(1.0, dist_to_goal / 5.0)

    # Scan the forward sector to apply additional safety scaling
    front_dist = min(
        (d for b, d in scans if abs(b) <= FRONT_ANGLE),
        default=6.0,
    )

    # If something is very close ahead, stop completely
    if front_dist < FRONT_STOP:
        speed_factor = 0.0
    elif front_dist < SAFE_FRONT:
        # Scale speed linearly between 0 and 1 as the obstacle recedes
        speed_factor = (front_dist - FRONT_STOP) / (SAFE_FRONT - FRONT_STOP)
    else:
        speed_factor = 1.0

    v = MAX_SPEED * align_factor * goal_factor * speed_factor
    # ---------------------------------------------------------------------

    return v, w, False


# ========================= [END EDIT REGION] ===============================
```