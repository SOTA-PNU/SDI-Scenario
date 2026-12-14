```python
# [EDIT REGION] mission controller - modify ONLY this block
# ===========================================================================


def controller(t, pose, env):
    """
    Deterministic potential‑field controller.

    * Attractive component points toward the goal.
    * Repulsive component is summed from every ray‑scan hit that lies
      inside ``REPEL_RANGE`` (obstacles farther away are ignored).
    * The resulting vector (attractive + repulsive) defines the desired
      heading.  The robot turns proportionally to the heading error and
      moves forward with a speed that is reduced when the repulsive influence
      is strong.
    * When the robot is inside the position‑ and yaw‑tolerances it stops and
      signals success.
    """
    # ----------------------------------------------------------------------
    # 1) unpack pose and goal
    # ----------------------------------------------------------------------
    x, y, yaw = pose
    goal_x, goal_y, goal_yaw = GOAL

    # ----------------------------------------------------------------------
    # 2) helpers
    # ----------------------------------------------------------------------
    def wrap_angle(a):
        """Wrap angle to [-π, π]."""
        return (a + math.pi) % (2 * math.pi) - math.pi

    # ----------------------------------------------------------------------
    # 3) geometric relationship to the goal (robot‑centric)
    # ----------------------------------------------------------------------
    dx = goal_x - x
    dy = goal_y - y
    dist_to_goal = math.hypot(dx, dy)

    # rotate goal vector into robot frame (heading = 0)
    cos_y = math.cos(yaw)
    sin_y = math.sin(yaw)
    goal_local_x =  cos_y * dx + sin_y * dy
    goal_local_y = -sin_y * dx + cos_y * dy

    # unit attractive direction (if we are exactly on the goal the vector is zero)
    if goal_local_x == 0 and goal_local_y == 0:
        attr_x, attr_y = 0.0, 0.0
    else:
        norm = math.hypot(goal_local_x, goal_local_y)
        attr_x = goal_local_x / norm
        attr_y = goal_local_y / norm

    # ----------------------------------------------------------------------
    # 4) parameters
    # ----------------------------------------------------------------------
    MAX_SPEED = 0.8          # m/s – safe moderate speed
    MAX_ANGULAR = 1.0        # rad/s
    KP_ANGLE = 2.0           # gain for heading error
    REPEL_RANGE = 2.0        # meters – only obstacles closer than this matter
    K_REPEL = 0.6            # repulsion gain
    SAFETY_STOP = 0.25       # stop forward motion if something this close ahead

    # ----------------------------------------------------------------------
    # 5) ray‑scan → repulsive field (robot frame)
    # ----------------------------------------------------------------------
    scans = env.raycast_scan()                     # [(bearing, distance), ...]
    rep_x, rep_y = 0.0, 0.0                         # accumulated repulsive vector

    # consider only valid hits (distance < max_range == 6.0)
    for bearing, distance in scans:
        if distance >= REPEL_RANGE or distance == 6.0:
            continue                               # ignore far or missed beams
        # classic inverse‑square repulsion (clipped to avoid division by zero)
        influence = K_REPEL * (1.0 / distance - 1.0 / REPEL_RANGE) / (distance ** 2)
        # unit vector pointing **away** from the obstacle (opposite bearing)
        ux = -math.cos(bearing)
        uy = -math.sin(bearing)
        rep_x += influence * ux
        rep_y += influence * uy

    # ----------------------------------------------------------------------
    # 6) combine attractive and repulsive vectors
    # ----------------------------------------------------------------------
    # weight attractive component so that it dominates when no close obstacle
    ATTR_WEIGHT = 1.0
    comb_x = ATTR_WEIGHT * attr_x + rep_x
    comb_y = ATTR_WEIGHT * attr_y + rep_y

    # if the combined vector is (near) zero – e.g. trapped – fall back to
    # turning toward the goal direction.
    if math.hypot(comb_x, comb_y) < 1e-3:
        comb_x, comb_y = attr_x, attr_y

    # desired heading in robot frame (0 = straight ahead)
    desired_heading = math.atan2(comb_y, comb_x)
    heading_error = wrap_angle(desired_heading)      # already robot‑centric

    # ----------------------------------------------------------------------
    # 7) command generation
    # ----------------------------------------------------------------------
    # angular velocity – proportional to heading error, clipped
    w = max(-MAX_ANGULAR, min(MAX_ANGULAR, KP_ANGLE * heading_error))

    # forward speed – reduced when we need to turn sharply
    turn_factor = max(0.0, 1.0 - abs(heading_error) / (math.pi / 2))
    v = MAX_SPEED * turn_factor

    # additional slowdown when we are close to the goal (smooth stop)
    if dist_to_goal < 1.5:
        v *= dist_to_goal / 1.5

    # emergency stop if something is extremely close directly ahead
    front_beams = [d for b, d in scans if abs(b) <= math.radians(30)]
    min_front = min(front_beams) if front_beams else 6.0
    if min_front < SAFETY_STOP:
        v = 0.0

    # ----------------------------------------------------------------------
    # 8) goal check
    # ----------------------------------------------------------------------
    done = False
    if (dist_to_goal <= MISSION["position_tolerance_m"] and
            abs(wrap_angle(goal_yaw - yaw)) <= MISSION["yaw_tolerance_rad"]):
        v = 0.0
        w = 0.0
        done = True

    return v, w, done


# ========================= [END EDIT REGION] ===============================
```