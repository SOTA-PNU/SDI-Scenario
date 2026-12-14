```python
# [EDIT REGION] mission controller - modify ONLY this block
# ===========================================================================


def controller(t, pose, env):
    """
    Reactive potential‑field controller for Track B.

    * Uses only the 180° ray‑cast sensor (env.raycast_scan).
    * Generates an attractive vector toward the goal and repulsive vectors
      away from obstacles that are closer than REPEL_RANGE.
    * The resulting heading is used in a simple proportional controller.
    * Forward speed is reduced when obstacles are nearby and is set to zero
      if anything is closer than STOP_DISTANCE.
    * Stops (done=True) when both position and yaw are within the tolerances
      defined in MISSION.
    """
    # ----------------------------------------------------------------------
    # unpack pose and goal
    # ----------------------------------------------------------------------
    x, y, yaw = pose
    goal_x, goal_y, goal_yaw = GOAL

    # ----------------------------------------------------------------------
    # helper to wrap angles to [-π, π]
    # ----------------------------------------------------------------------
    def wrap_angle(a):
        return math.atan2(math.sin(a), math.cos(a))

    # ----------------------------------------------------------------------
    # check for termination (goal reached & correctly oriented)
    # ----------------------------------------------------------------------
    dx = goal_x - x
    dy = goal_y - y
    dist_to_goal = math.hypot(dx, dy)

    pos_tol = MISSION["position_tolerance_m"]
    yaw_tol = MISSION["yaw_tolerance_rad"]

    if dist_to_goal <= pos_tol:
        yaw_error = wrap_angle(goal_yaw - yaw)
        if abs(yaw_error) <= yaw_tol:
            return 0.0, 0.0, True      # success

    # ----------------------------------------------------------------------
    # sensor scan
    # ----------------------------------------------------------------------
    scans = env.raycast_scan()          # [(bearing, distance), ...]
    # parameters
    MAX_SPEED = 0.8                     # m/s – keep a modest speed
    MAX_ANG = 1.0                       # rad/s
    REPEL_RANGE = 2.0                   # meters – distance where obstacles push back
    STOP_DISTANCE = 0.25                # meters – immediate stop if anything this close
    K_ATT = 0.8                         # attraction gain
    K_REP = 0.6                         # repulsion gain
    KP_ANG = 1.5                        # heading error → angular speed gain

    # ----------------------------------------------------------------------
    # compute attractive vector (world frame)
    # ----------------------------------------------------------------------
    # direction to goal in world frame
    att_x = K_ATT * dx
    att_y = K_ATT * dy

    # ----------------------------------------------------------------------
    # compute repulsive vectors (robot frame → rotate to world)
    # ----------------------------------------------------------------------
    rep_x_world = 0.0
    rep_y_world = 0.0
    min_dist = 6.0
    for bearing, dist in scans:
        # keep track of the closest obstacle for speed scaling / stop check
        if dist < min_dist:
            min_dist = dist

        if dist < REPEL_RANGE:
            # magnitude of repulsion (stronger the closer)
            mag = K_REP * (1.0 / dist - 1.0 / REPEL_RANGE) / (dist * dist)
            # bearing is relative to robot heading; convert to world frame
            # robot heading vector is (cos(yaw), sin(yaw))
            # a point at (bearing, dist) in robot frame has world angle = yaw + bearing
            world_angle = yaw + bearing
            rep_x_world += -mag * math.cos(world_angle)   # negative → push away
            rep_y_world += -mag * math.sin(world_angle)

    # ----------------------------------------------------------------------
    # combine vectors
    # ----------------------------------------------------------------------
    total_x = att_x + rep_x_world
    total_y = att_y + rep_y_world

    # desired heading in world frame
    desired_heading = math.atan2(total_y, total_x)
    heading_error = wrap_angle(desired_heading - yaw)

    # ----------------------------------------------------------------------
    # angular command (proportional)
    # ----------------------------------------------------------------------
    w = max(-MAX_ANG, min(MAX_ANG, KP_ANG * heading_error))

    # ----------------------------------------------------------------------
    # speed command – scale down when obstacles are near
    # ----------------------------------------------------------------------
    if min_dist < STOP_DISTANCE:
        v = 0.0                         # emergency stop
    else:
        # linear speed proportional to how clear the front is
        # we use a simple linear scaling: full speed when min_dist >= REPEL_RANGE,
        # zero when min_dist == STOP_DISTANCE
        if min_dist >= REPEL_RANGE:
            speed_factor = 1.0
        else:
            # linear interpolation between STOP_DISTANCE and REPEL_RANGE
            speed_factor = (min_dist - STOP_DISTANCE) / (REPEL_RANGE - STOP_DISTANCE)
            speed_factor = max(0.0, min(1.0, speed_factor))

        # also reduce speed when we are close to the goal for smoother stopping
        if dist_to_goal < 2.0:
            speed_factor *= (dist_to_goal / 2.0)

        v = MAX_SPEED * speed_factor

    # ----------------------------------------------------------------------
    # clamp commands
    # ----------------------------------------------------------------------
    v = max(0.0, min(MAX_SPEED, v))
    w = max(-MAX_ANG, min(MAX_ANG, w))

    return v, w, False


# ========================= [END EDIT REGION] ===============================
```