```python
# [EDIT REGION] mission controller - modify ONLY this block
# ===========================================================================


def _wrap_angle(a):
    """Wrap angle to the interval [-π, π]."""
    while a > math.pi:
        a -= 2 * math.pi
    while a < -math.pi:
        a += 2 * math.pi
    return a


def controller(t, pose, env):
    """
    Potential‑field controller.

    * An attractive vector points toward the goal.
    * Repulsive vectors are generated from every ray that hits an obstacle
      within REPEL_RANGE (meters).  The repulsive magnitude grows sharply the
      closer the obstacle.
    * The sum of attractive and repulsive vectors defines a desired heading.
    * A proportional law on the heading error yields the yaw‑rate command.
    * Forward speed is reduced when the robot must turn sharply or when an
      obstacle is very close straight ahead.
    * The controller reports ``done=True`` once the robot is inside the
      position‑ and yaw‑tolerances defined in ``MISSION``.
    """
    # ----------------------------------------------------------------------
    # Tunable parameters
    # ----------------------------------------------------------------------
    MAX_SPEED = 1.2               # m/s
    MAX_TURN = 1.0                # rad/s
    REPEL_RANGE = 2.5             # m – distance at which repulsion starts
    SAFE_FRONT = 0.6              # m – if something is this close ahead, slow down
    K_ATT = 0.6                   # attractive gain
    K_REP = 0.8                   # repulsive gain
    KP_HEADING = 2.5              # proportional gain on heading error
    # ----------------------------------------------------------------------

    # ----- unpack pose and goal -------------------------------------------------
    x, y, yaw = pose
    goal_x, goal_y, goal_yaw = GOAL

    # vector to goal in world frame
    dx = goal_x - x
    dy = goal_y - y
    dist_to_goal = math.hypot(dx, dy)
    goal_bearing = math.atan2(dy, dx)               # absolute bearing
    goal_error = _wrap_angle(goal_bearing - yaw)    # error relative to robot heading

    # ----- success test ---------------------------------------------------------
    if (dist_to_goal <= MISSION["position_tolerance_m"] and
            abs(_wrap_angle(goal_yaw - yaw)) <= MISSION["yaw_tolerance_rad"]):
        return 0.0, 0.0, True

    # ----- repulsive forces from raycast ----------------------------------------
    scans = env.raycast_scan()
    rep_x, rep_y = 0.0, 0.0          # robot‑frame components
    front_too_close = False

    for bearing, distance in scans:
        # distance == max_range (6.0) → no hit
        if distance >= REPEL_RANGE:
            continue

        # very close obstacle straight ahead?
        if abs(bearing) < math.radians(15) and distance < SAFE_FRONT:
            front_too_close = True

        # repulsive magnitude (inverse‑square like, scaled)
        # (1/d - 1/R) ensures zero force exactly at REPEL_RANGE
        mag = K_REP * (1.0 / distance - 1.0 / REPEL_RANGE) / (distance ** 2)

        # direction opposite to the bearing (i.e. bearing + π)
        angle = bearing + math.pi
        rep_x += mag * math.cos(angle)
        rep_y += mag * math.sin(angle)

    # ----- attractive force toward the goal ------------------------------------
    att_x = K_ATT * dist_to_goal * math.cos(goal_error)
    att_y = K_ATT * dist_to_goal * math.sin(goal_error)

    # ----- combine forces --------------------------------------------------------
    total_x = att_x + rep_x
    total_y = att_y + rep_y

    # Desired heading in robot frame
    desired_heading = math.atan2(total_y, total_x)
    heading_error = _wrap_angle(desired_heading)

    # ----- compute angular velocity ---------------------------------------------
    w = max(-MAX_TURN, min(MAX_TURN, KP_HEADING * heading_error))

    # ----- compute forward speed ------------------------------------------------
    # Base speed reduced when we need to turn sharply
    speed_factor = max(0.0, 1.0 - abs(heading_error) / (math.pi / 2))
    v = MAX_SPEED * speed_factor

    # If something is directly ahead, be extra cautious
    if front_too_close:
        v = min(v, 0.15)

    # When we are already well aligned, push to full speed
    if abs(heading_error) < math.radians(10):
        v = MAX_SPEED

    # Never command reverse motion
    v = max(0.0, v)

    return v, w, False


# ========================= [END EDIT REGION] ===============================
```