```python
# [EDIT REGION] mission controller - modify ONLY this block
# ===========================================================================


def _norm_angle(angle):
    """Wrap angle to [-pi, pi]."""
    while angle > math.pi:
        angle -= 2.0 * math.pi
    while angle < -math.pi:
        angle += 2.0 * math.pi
    return angle


def controller(t, pose, env):
    """
    Reactive controller for Track B.

    * Drives toward the goal while respecting a simple potential‑field
      repulsion from any obstacle detected within SAFE_RANGE.
    * If something is very close in front, the robot stops forward motion
      and rotates toward the direction with the greatest clearance.
    * Stops when both position and yaw are inside the tolerances.
    """
    # ----------------------------------------------------------------------
    # Tunable parameters (all distances are in metres, angles in radians)
    # ----------------------------------------------------------------------
    MAX_SPEED = 1.0               # maximum forward speed
    MAX_ANG_SPEED = 1.0           # maximum yaw rate
    SAFE_RANGE = 2.0              # distance within which obstacles repel the robot
    CLOSE_FRONT = 0.45            # if something this close ahead → stop forward
    FRONT_ANGLE = math.radians(30)  # sector considered “ahead” for the stop check
    K_REP = 1.5                   # weight of the repulsive vector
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
        # Goal reached – stop the robot
        return 0.0, 0.0, True

    # ----- sensor scan ------------------------------------------------------
    scan = env.raycast_scan()  # 61 beams, 180°, max_range=6.0

    # Minimum distance in the forward sector (used for an emergency stop)
    min_front_dist = None
    for bearing, distance in scan:
        if abs(bearing) <= FRONT_ANGLE:
            if min_front_dist is None or distance < min_front_dist:
                min_front_dist = distance

    # ----- repulsive vector (potential‑field style) -------------------------
    rep_x = 0.0
    rep_y = 0.0
    for bearing, distance in scan:
        if distance < SAFE_RANGE:                     # only consider close obstacles
            weight = (SAFE_RANGE - distance) / SAFE_RANGE
            # Vector pointing *away* from the obstacle, expressed in robot frame
            rep_x += -weight * math.cos(bearing)
            rep_y += -weight * math.sin(bearing)

    # Goal direction expressed in robot frame (unit vector)
    goal_vec_x = math.cos(angle_error)
    goal_vec_y = math.sin(angle_error)

    # Combine attractive (goal) and repulsive vectors
    comb_x = goal_vec_x + K_REP * rep_x
    comb_y = goal_vec_y + K_REP * rep_y
    steer_angle = math.atan2(comb_y, comb_x)          # desired heading change

    # ----- angular velocity -------------------------------------------------
    w = max(-MAX_ANG_SPEED, min(MAX_ANG_SPEED, steer_angle))

    # ----- forward speed ----------------------------------------------------
    # If something is very close ahead, stop forward motion and rely on rotation.
    if min_front_dist is not None and min_front_dist < CLOSE_FRONT:
        v = 0.0
    else:
        # Base speed proportional to clearance ahead (up to SAFE_RANGE)
        if min_front_dist is None:
            clearance_factor = 1.0
        else:
            clearance_factor = min(1.0, min_front_dist / SAFE_RANGE)

        # Slow down when we are close to the goal to improve final accuracy
        if dist_to_goal < 2.0:
            goal_factor = dist_to_goal / 2.0
        else:
            goal_factor = 1.0

        v = MAX_SPEED * clearance_factor * goal_factor

    # Clamp forward speed to allowed range
    v = max(0.0, min(MAX_SPEED, v))

    return v, w, False


# ========================= [END EDIT REGION] ===============================
```