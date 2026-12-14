```python
# [EDIT REGION] mission controller - modify ONLY this block
# ===========================================================================

# ---- simple persistent state -------------------------------------------------
# These globals survive across controller calls.  They are **not** imports,
# they merely remember a last‑turn direction and a “stuck” counter.
_last_turn = 1          # 1 → turn left, -1 → turn right (initial guess)
_stuck_counter = 0      # counts consecutive steps with almost no motion


def controller(t, pose, env):
    """
    Conservative potential‑field controller (Track B).

    * Uses only `env.raycast_scan()` (180° forward fan, 61 beams).
    * Attractive vector points to the goal.
    * Repulsive vectors are generated from every beam that sees an obstacle
      inside `SAFE_RANGE`.  The repulsion strength grows quickly as distance
      shrinks and is weighted by `cos(bearing)` so that obstacles straight
      ahead push harder than those at the side.
    * Forward speed is kept modest (≤ 0.7 m/s) and is reduced when anything
      is nearer than `SAFE_RANGE`; it is forced to zero if an obstacle is
      closer than `STOP_DIST`.
    * If the robot appears “stuck” (very low speed and almost no heading
      error for a short while) it forces a turn in the opposite direction
      of the last turn to try to get out.
    * The mission ends (`done=True`) when the robot is inside the position
      tolerance **and** its yaw error is within the yaw tolerance.
    """
    # ----------------------------------------------------------------------
    # unpack pose and goal
    # ----------------------------------------------------------------------
    global _last_turn, _stuck_counter

    x, y, yaw = pose
    goal_x, goal_y, goal_yaw = GOAL

    # ----------------------------------------------------------------------
    # helpers
    # ----------------------------------------------------------------------
    def wrap_angle(a):
        """Wrap angle to [-π, π]."""
        return math.atan2(math.sin(a), math.cos(a))

    # ----------------------------------------------------------------------
    # termination test
    # ----------------------------------------------------------------------
    dx = goal_x - x
    dy = goal_y - y
    dist_to_goal = math.hypot(dx, dy)

    pos_tol = MISSION["position_tolerance_m"]
    yaw_tol = MISSION["yaw_tolerance_rad"]
    if dist_to_goal <= pos_tol:
        yaw_err = wrap_angle(goal_yaw - yaw)
        if abs(yaw_err) <= yaw_tol:
            return 0.0, 0.0, True      # success

    # ----------------------------------------------------------------------
    # sensor scan
    # ----------------------------------------------------------------------
    scans = env.raycast_scan()               # [(bearing, distance), ...]

    # ----------------------------------------------------------------------
    # parameters (tuned for safety)
    # ----------------------------------------------------------------------
    MAX_SPEED = 0.7          # m/s – modest forward speed
    MAX_ANG   = 1.2          # rad/s – maximum turn rate
    SAFE_RANGE = 1.2         # meters – start repelling inside this radius
    STOP_DIST  = 0.25        # meters – immediate stop if anything this close
    K_ATT = 0.9              # attraction gain
    K_REP = 1.0              # repulsion gain
    KP_ANG = 1.5             # heading‑error → angular speed gain

    # ----------------------------------------------------------------------
    # attractive vector (world frame)
    # ----------------------------------------------------------------------
    att_x = K_ATT * dx
    att_y = K_ATT * dy

    # ----------------------------------------------------------------------
    # repulsive vectors (world frame)
    # ----------------------------------------------------------------------
    rep_x_world = 0.0
    rep_y_world = 0.0
    min_dist = 6.0          # track the closest obstacle for speed scaling

    for bearing, dist in scans:
        # update closest distance
        if dist < min_dist:
            min_dist = dist

        # consider only obstacles inside SAFE_RANGE for repulsion
        if dist < SAFE_RANGE:
            # weight by how directly the obstacle lies ahead (cosine of bearing)
            front_weight = max(0.0, math.cos(bearing))
            # repulsion magnitude – grows sharply as distance shrinks
            mag = K_REP * (SAFE_RANGE - dist) / (dist * dist) * front_weight

            # bearing is relative to robot heading; convert to world angle
            world_angle = yaw + bearing
            # push away → opposite direction
            rep_x_world += -mag * math.cos(world_angle)
            rep_y_world += -mag * math.sin(world_angle)

    # ----------------------------------------------------------------------
    # combine vectors
    # ----------------------------------------------------------------------
    total_x = att_x + rep_x_world
    total_y = att_y + rep_y_world

    # Desired heading (world frame)
    desired_heading = math.atan2(total_y, total_x)
    heading_error = wrap_angle(desired_heading - yaw)

    # ----------------------------------------------------------------------
    # angular command (proportional)
    # ----------------------------------------------------------------------
    w = max(-MAX_ANG, min(MAX_ANG, KP_ANG * heading_error))

    # ----------------------------------------------------------------------
    # forward speed command
    # ----------------------------------------------------------------------
    if min_dist < STOP_DIST:
        # Emergency stop – keep turning in place
        v = 0.0
    else:
        # Speed scales linearly from 0 at STOP_DIST to full speed at SAFE_RANGE
        if min_dist >= SAFE_RANGE:
            speed_factor = 1.0
        else:
            speed_factor = (min_dist - STOP_DIST) / (SAFE_RANGE - STOP_DIST)

        # Additional slowdown when we are close to the goal for a smoother stop
        if dist_to_goal < 2.0:
            speed_factor *= dist_to_goal / 2.0

        v = MAX_SPEED * speed_factor

    # ----------------------------------------------------------------------
    # stuck detection – if we are barely moving and heading error is tiny,
    # force a turn in the opposite direction of the last turn.
    # ----------------------------------------------------------------------
    if v < 0.05 and abs(heading_error) < 0.1:
        _stuck_counter += 1
        if _stuck_counter > 30:          # ~0.5 s of being stuck
            # reverse turn direction
            _last_turn = -_last_turn
            w = _last_turn * MAX_ANG
            v = 0.0
            _stuck_counter = 0
    else:
        _stuck_counter = 0                # reset when we make progress

    # Remember the current turn direction for the next “stuck” episode
    if w > 0.1:
        _last_turn = 1
    elif w < -0.1:
        _last_turn = -1

    # ----------------------------------------------------------------------
    # clamp to allowed limits
    # ----------------------------------------------------------------------
    v = max(0.0, min(MAX_SPEED, v))
    w = max(-MAX_ANG, min(MAX_ANG, w))

    return v, w, False


# ========================= [END EDIT REGION] ===============================
```