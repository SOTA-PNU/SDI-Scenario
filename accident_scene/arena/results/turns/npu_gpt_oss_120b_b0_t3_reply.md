```python
# [EDIT REGION] mission controller - modify ONLY this block
# ===========================================================================


def controller(t, pose, env):
    """
    Conservative potential‑field controller (Track B).

    * Only the 180° ray‑cast sensor is used.
    * An attractive vector points to the goal.
    * Repulsive vectors are generated for every obstacle inside a safety radius.
      The repulsion is stronger the closer the obstacle and the more it lies
      directly in front of the robot (weight by cos(bearing)).
    * Forward speed is kept low (≤ 0.5 m/s) and is reduced when anything is
      closer than the safety radius; it is forced to zero if an obstacle is
      nearer than STOP_DISTANCE.
    * The robot stops (done=True) when it is inside the position tolerance and
      its yaw error is within the yaw tolerance.
    """
    # ----------------------------------------------------------------------
    # unpack current pose and goal pose
    # ----------------------------------------------------------------------
    x, y, yaw = pose
    goal_x, goal_y, goal_yaw = GOAL

    # ----------------------------------------------------------------------
    # helper: wrap angle to [-π, π]
    # ----------------------------------------------------------------------
    def wrap_angle(a):
        return math.atan2(math.sin(a), math.cos(a))

    # ----------------------------------------------------------------------
    # termination test – position + yaw within tolerances
    # ----------------------------------------------------------------------
    dx = goal_x - x
    dy = goal_y - y
    dist_to_goal = math.hypot(dx, dy)

    pos_tol = MISSION["position_tolerance_m"]
    yaw_tol = MISSION["yaw_tolerance_rad"]
    if dist_to_goal <= pos_tol:
        yaw_err = wrap_angle(goal_yaw - yaw)
        if abs(yaw_err) <= yaw_tol:
            return 0.0, 0.0, True          # success

    # ----------------------------------------------------------------------
    # sensor scan
    # ----------------------------------------------------------------------
    scans = env.raycast_scan()               # [(bearing, distance), ...]

    # ----------------------------------------------------------------------
    # parameters (tuned conservatively)
    # ----------------------------------------------------------------------
    MAX_SPEED = 0.5          # m/s – modest speed to give plenty of reaction time
    MAX_ANG   = 1.0          # rad/s
    SAFE_DIST = 1.0          # meters – start repelling inside this radius
    STOP_DIST = 0.25         # meters – emergency stop if anything this close
    K_ATT = 0.9              # attraction gain
    K_REP = 1.2              # repulsion gain
    KP_ANG = 1.5             # heading‑error → angular speed gain

    # ----------------------------------------------------------------------
    # attractive vector (world frame)
    # ----------------------------------------------------------------------
    att_x = K_ATT * dx
    att_y = K_ATT * dy

    # ----------------------------------------------------------------------
    # repulsive contribution (world frame)
    # ----------------------------------------------------------------------
    rep_x = 0.0
    rep_y = 0.0
    min_dist = 6.0           # will hold the distance to the closest obstacle

    for bearing, dist in scans:
        # update closest‑obstacle distance (used for speed scaling)
        if dist < min_dist:
            min_dist = dist

        # only consider obstacles inside the safety radius
        if dist < SAFE_DIST:
            # weight by how directly the obstacle lies ahead (cosine of bearing)
            # obstacles to the side have less influence
            front_weight = max(0.0, math.cos(bearing))
            # magnitude grows quickly as distance shrinks
            mag = K_REP * (SAFE_DIST - dist) / (dist * dist) * front_weight

            # bearing is relative to robot heading; convert to world angle
            world_angle = yaw + bearing
            # push *away* from the obstacle → negative direction
            rep_x += -mag * math.cos(world_angle)
            rep_y += -mag * math.sin(world_angle)

    # ----------------------------------------------------------------------
    # combine attractive and repulsive vectors
    # ----------------------------------------------------------------------
    total_x = att_x + rep_x
    total_y = att_y + rep_y

    # desired heading (world frame) – atan2 is safe even if total vector is tiny
    desired_heading = math.atan2(total_y, total_x)
    heading_error = wrap_angle(desired_heading - yaw)

    # ----------------------------------------------------------------------
    # angular command (simple proportional controller)
    # ----------------------------------------------------------------------
    w = max(-MAX_ANG, min(MAX_ANG, KP_ANG * heading_error))

    # ----------------------------------------------------------------------
    # speed command – scale down near obstacles and near the goal
    # ----------------------------------------------------------------------
    if min_dist < STOP_DIST:
        # immediate stop – turn in place until the path clears
        v = 0.0
    else:
        # linear scaling: full speed when min_dist >= SAFE_DIST,
        # zero speed at STOP_DIST
        if min_dist >= SAFE_DIST:
            speed_factor = 1.0
        else:
            speed_factor = (min_dist - STOP_DIST) / (SAFE_DIST - STOP_DIST)

        # additional slowdown when we are close to the goal for a smoother stop
        if dist_to_goal < 2.0:
            speed_factor *= dist_to_goal / 2.0

        v = MAX_SPEED * speed_factor

    # ----------------------------------------------------------------------
    # clamp commands to allowed limits
    # ----------------------------------------------------------------------
    v = max(0.0, min(MAX_SPEED, v))
    w = max(-MAX_ANG, min(MAX_ANG, w))

    return v, w, False


# ========================= [END EDIT REGION] ===============================
```