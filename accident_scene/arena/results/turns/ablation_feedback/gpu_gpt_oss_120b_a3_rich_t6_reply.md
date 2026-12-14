```python
# [EDIT REGION] mission controller - modify ONLY this block
# ===========================================================================


def controller(t, pose, env):
    """
    Reactive potential‑field controller.

    * Attractive component – points toward the goal.
    * Repulsive component – for every ray‑cast hit inside a safety distance it
      adds a turning bias away from the obstacle.
    * The resulting heading is used in a simple P‑controller for angular speed.
    * Forward speed is reduced when the robot is poorly aligned, when it is
      close to the goal, or when an obstacle is very near in front.
    * The controller finishes (done=True) when both position and yaw are within
      the tolerances defined in ``MISSION``.
    """
    # ----------------------------------------------------------------------
    # unpack pose and goal
    # ----------------------------------------------------------------------
    x, y, yaw = pose                     # robot pose in world frame
    goal_x, goal_y, goal_yaw = GOAL       # goal pose in world frame

    # ----------------------------------------------------------------------
    # helpers
    # ----------------------------------------------------------------------
    def wrap(a):
        """Wrap angle to [-π, π]."""
        return (a + math.pi) % (2 * math.pi) - math.pi

    # ----------------------------------------------------------------------
    # geometry to goal
    # ----------------------------------------------------------------------
    dx = goal_x - x
    dy = goal_y - y
    distance_to_goal = math.hypot(dx, dy)
    angle_to_goal = math.atan2(dy, dx)          # world heading toward goal

    # ----------------------------------------------------------------------
    # parameters (tuned for the arena)
    # ----------------------------------------------------------------------
    MAX_SPEED = 0.8            # m/s – modest to keep a safety margin
    MAX_ANG = 1.0              # rad/s
    KP_ANG = 2.0               # proportional gain for heading error
    SAFETY_DIST = 0.9          # m – distance at which a ray creates repulsion
    CLOSE_DIST = 0.4           # m – stop forward motion when this close
    GOAL_SLOW_DIST = 1.0       # m – start slowing when nearer than this
    REPULSE_GAIN = 1.5         # how strongly a close obstacle bends the heading

    # ----------------------------------------------------------------------
    # ray‑cast processing – compute repulsive heading offset
    # ----------------------------------------------------------------------
    scans = env.raycast_scan()                 # [(bearing, distance), ...]
    heading_offset = 0.0
    min_dist = 6.0                             # track the closest obstacle overall

    for bearing, dist in scans:
        # ignore max‑range readings (no hit)
        if dist >= 6.0:
            continue

        # update global closest distance
        if dist < min_dist:
            min_dist = dist

        # only create a repulsive effect when the obstacle is inside the safety zone
        if dist < SAFETY_DIST:
            # strength grows linearly as the obstacle gets nearer
            strength = (SAFETY_DIST - dist) / SAFETY_DIST   # 0 … 1
            # turning away: opposite sign of the bearing
            heading_offset += -bearing * strength * REPULSE_GAIN

    # ----------------------------------------------------------------------
    # desired world heading = goal direction + repulsive offset
    # ----------------------------------------------------------------------
    desired_world_heading = angle_to_goal + heading_offset
    heading_error = wrap(desired_world_heading - yaw)   # error in robot frame

    # ----------------------------------------------------------------------
    # angular command (P‑controller, clamped)
    # ----------------------------------------------------------------------
    w = max(-MAX_ANG, min(MAX_ANG, KP_ANG * heading_error))

    # ----------------------------------------------------------------------
    # forward speed command
    # ----------------------------------------------------------------------
    # Base speed scaled by how well we are aligned with the desired heading
    align_factor = max(0.0, 1.0 - abs(heading_error) / (math.pi / 2))
    v = MAX_SPEED * align_factor

    # Slow down when we are near the goal
    if distance_to_goal < GOAL_SLOW_DIST:
        v *= distance_to_goal / GOAL_SLOW_DIST

    # If an obstacle is extremely close in front, stop forward motion
    if min_dist < CLOSE_DIST:
        v = 0.0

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