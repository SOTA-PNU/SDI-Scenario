```python
# [EDIT REGION] mission controller - modify ONLY this block
# ===========================================================================


def _norm_angle(a):
    """Wrap angle to [-π, π]."""
    while a > math.pi:
        a -= 2.0 * math.pi
    while a < -math.pi:
        a += 2.0 * math.pi
    return a


def _clamp(v, lo, hi):
    """Clamp value between lo and hi."""
    return max(lo, min(hi, v))


def controller(t, pose, env):
    """
    Simple potential‑field controller (Track B).

    * Attractive force points toward the goal.
    * Repulsive force pushes away from any obstacle detected within OBSTACLE_RANGE.
    * Forward speed is reduced proportionally to the magnitude of the repulsive
      component; when something is very close directly ahead the robot stops and
      rotates to a safer heading.
    * Mission ends when position & yaw are inside the tolerances.
    """
    # ----------------------------------------------------------------------
    # Tunable parameters (distances in metres, angles in radians)
    # ----------------------------------------------------------------------
    MAX_SPEED = 1.0               # m/s
    MAX_ANG_SPEED = 1.0           # rad/s
    OBSTACLE_RANGE = 2.0          # only obstacles closer than this influence the robot
    SAFE_FRONT = 0.6              # if something this close ahead → stop forward motion
    FRONT_ANGLE = math.radians(15)  # sector considered “directly ahead”
    K_ATT = 1.0                   # attractive gain
    K_REP = 0.8                   # repulsive gain
    # ----------------------------------------------------------------------

    x, y, yaw = pose
    goal_x, goal_y, goal_yaw = GOAL

    # ----- vector to goal (world frame) ------------------------------------
    dx = goal_x - x
    dy = goal_y - y
    dist_to_goal = math.hypot(dx, dy)
    goal_dir_world = math.atan2(dy, dx)
    angle_error = _norm_angle(goal_dir_world - yaw)

    # ----- termination ------------------------------------------------------
    if (dist_to_goal <= MISSION["position_tolerance_m"] and
            abs(_norm_angle(goal_yaw - yaw)) <= MISSION["yaw_tolerance_rad"]):
        return 0.0, 0.0, True

    # ----- sensor scan ------------------------------------------------------
    scan = env.raycast_scan()          # 61 beams, 180°, max_range = 6.0

    # ----- repulsive force (robot‑frame) -----------------------------------
    rep_x = 0.0
    rep_y = 0.0
    front_dist = None                 # distance of the most obstructing front beam
    for bearing, dist in scan:
        # keep track of the closest thing in the narrow front sector
        if abs(bearing) <= FRONT_ANGLE:
            front_dist = dist if front_dist is None else min(front_dist, dist)

        # repulsive contribution for obstacles inside OBSTACLE_RANGE
        if dist < OBSTACLE_RANGE:
            # magnitude grows the closer the obstacle
            mag = K_REP * (1.0 / dist - 1.0 / OBSTACLE_RANGE)
            # direction away from the obstacle (opposite bearing)
            rep_x += -mag * math.cos(bearing)
            rep_y += -mag * math.sin(bearing)

    # If no front beam reported a hit, treat it as clear (max_range = 6.0)
    if front_dist is None:
        front_dist = 6.0

    # ----- attractive force (robot‑frame) -----------------------------------
    att_x = K_ATT * math.cos(angle_error)
    att_y = K_ATT * math.sin(angle_error)

    # ----- combine forces ----------------------------------------------------
    tot_x = att_x + rep_x
    tot_y = att_y + rep_y

    # Desired heading change relative to current heading
    steer_angle = math.atan2(tot_y, tot_x)

    # Angular velocity command
    w = _clamp(steer_angle, -MAX_ANG_SPEED, MAX_ANG_SPEED)

    # ----- forward speed -----------------------------------------------------
    # Reduce speed when repulsion is strong
    rep_norm = math.hypot(rep_x, rep_y)
    speed_factor = max(0.0, 1.0 - rep_norm)          # 0 → stop, 1 → full speed

    # Additional slowdown when we are close to the goal (for final accuracy)
    if dist_to_goal < 2.0:
        speed_factor *= (dist_to_goal / 2.0)

    v = MAX_SPEED * speed_factor

    # Emergency stop if something is very close directly ahead
    if front_dist < SAFE_FRONT:
        v = 0.0

    # Clamp forward speed to allowed limits
    v = _clamp(v, 0.0, MAX_SPEED)

    return v, w, False


# ========================= [END EDIT REGION] ===============================
```