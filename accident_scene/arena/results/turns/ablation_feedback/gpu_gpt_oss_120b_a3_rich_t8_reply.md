```python
# [EDIT REGION] mission controller - modify ONLY this block
# ===========================================================================


def controller(t, pose, env):
    """
    Reactive potential‑field controller.

    * Attractive vector points toward the goal.
    * Repulsive vectors are generated from every ray‑cast hit that lies inside
      a safety distance.  Each repulsive vector points **away** from the obstacle
      and its magnitude grows the nearer the obstacle is.
    * The sum of all vectors yields a desired heading, which is turned toward
      with a proportional controller.
    * Forward speed is scaled down when the robot is poorly aligned, when it is
      close to the goal, or when any obstacle is very close in front.
    * The controller finishes (done=True) when both position and yaw are inside
      the tolerances defined in ``MISSION``.
    """
    # ----------------------------------------------------------------------
    # unpack pose and goal
    # ----------------------------------------------------------------------
    x, y, yaw = pose                     # robot pose in world frame
    goal_x, goal_y, goal_yaw = GOAL       # goal pose in world frame

    # ----------------------------------------------------------------------
    # helper – wrap angle to [-π, π]
    # ----------------------------------------------------------------------
    def wrap(a):
        return (a + math.pi) % (2 * math.pi) - math.pi

    # ----------------------------------------------------------------------
    # geometry to goal (world frame)
    # ----------------------------------------------------------------------
    dx = goal_x - x
    dy = goal_y - y
    distance_to_goal = math.hypot(dx, dy)
    angle_to_goal = math.atan2(dy, dx)          # world heading toward goal
    # goal direction expressed in robot‑local frame
    goal_rel = wrap(angle_to_goal - yaw)

    # ----------------------------------------------------------------------
    # parameters (tuned for the arena)
    # ----------------------------------------------------------------------
    MAX_SPEED = 0.7            # m/s – top forward speed
    MAX_ANG = 1.0              # rad/s – top angular speed
    KP_ANG = 2.0               # proportional gain for heading error
    SAFETY_DIST = 1.2          # m – distance at which an obstacle creates repulsion
    STOP_DIST = 0.5            # m – if anything is this close, stop forward motion
    GOAL_SLOW_DIST = 1.0       # m – start slowing when nearer than this
    REPULSE_GAIN = 3.0         # strength of repulsive vectors
    MIN_FORWARD_WHILE_TURN = 0.1  # small forward component while turning around an obstacle

    # ----------------------------------------------------------------------
    # ray‑cast processing – build repulsive vector in robot frame
    # ----------------------------------------------------------------------
    scans = env.raycast_scan()                 # [(bearing, distance), ...]
    rep_x, rep_y = 0.0, 0.0
    min_any_dist = 6.0                         # track the absolute closest hit

    for bearing, dist in scans:
        # ignore max‑range readings (no hit)
        if dist >= 6.0:
            continue

        # update global closest distance
        if dist < min_any_dist:
            min_any_dist = dist

        # only create repulsion inside the safety zone
        if dist < SAFETY_DIST:
            # strength grows linearly as distance shrinks
            strength = (SAFETY_DIST - dist) / SAFETY_DIST   # 0 … 1
            # direction *away* from the obstacle (bearing + π)
            away = wrap(bearing + math.pi)
            rep_x += strength * REPULSE_GAIN * math.cos(away)
            rep_y += strength * REPULSE_GAIN * math.sin(away)

    # ----------------------------------------------------------------------
    # attractive vector (unit length) expressed in robot frame
    # ----------------------------------------------------------------------
    att_x = math.cos(goal_rel)
    att_y = math.sin(goal_rel)

    # ----------------------------------------------------------------------
    # combine attractive and repulsive vectors
    # ----------------------------------------------------------------------
    comb_x = att_x + rep_x
    comb_y = att_y + rep_y

    # Desired heading in robot frame (0 = straight ahead)
    desired_heading = math.atan2(comb_y, comb_x)
    heading_error = wrap(desired_heading)   # because robot heading = 0 in its own frame

    # ----------------------------------------------------------------------
    # angular command (P‑controller, clamped)
    # ----------------------------------------------------------------------
    w = max(-MAX_ANG, min(MAX_ANG, KP_ANG * heading_error))

    # ----------------------------------------------------------------------
    # forward speed command
    # ----------------------------------------------------------------------
    # Base speed reduced when the robot needs to turn sharply
    align_factor = max(0.0, 1.0 - abs(heading_error) / (math.pi / 2))
    v = MAX_SPEED * align_factor

    # Slow down when approaching the goal
    if distance_to_goal < GOAL_SLOW_DIST:
        v *= distance_to_goal / GOAL_SLOW_DIST

    # If something is very close in any direction, stop forward motion
    if min_any_dist < STOP_DIST:
        v = 0.0

    # If we are turning sharply (|heading_error| large) but still want to make
    # progress around an obstacle, keep a tiny forward component so we do not
    # spin in place forever.
    if v == 0.0 and abs(heading_error) > 0.2:
        v = MIN_FORWARD_WHILE_TURN

    # ----------------------------------------------------------------------
    # termination test (goal reached with correct orientation)
    # ----------------------------------------------------------------------
    done = False
    if (distance_to_goal <= MISSION["position_tolerance_m"] and
            abs(wrap(yaw - goal_yaw)) <= MISSION["yaw_tolerance_rad"]):
        v = 0.0
        w = 0.0
        done = True

    return v, w, done


# ========================= [END EDIT REGION] ===============================
```