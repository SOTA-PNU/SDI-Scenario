```python
# [EDIT REGION] mission controller - modify ONLY this block
# ===========================================================================


def controller(t, pose, env):
    """
    Deterministic reactive controller.

    • Drives toward the goal while respecting a modest speed limit.
    • Generates a repulsive field from any obstacle detected inside a
      ``repulse_range`` using the 180° ray‑scan.
    • The resultant vector (attractive + repulsive) defines a desired heading.
    • When the robot is inside the position‑ and yaw‑tolerances it stops and
      signals success.
    """
    # ----------------------------------------------------------------------
    # unpack pose and goal
    # ----------------------------------------------------------------------
    x, y, yaw = pose
    goal_x, goal_y, goal_yaw = GOAL

    # ----------------------------------------------------------------------
    # geometric helpers
    # ----------------------------------------------------------------------
    def wrap_angle(a):
        """Wrap angle to [-π, π]."""
        return (a + math.pi) % (2 * math.pi) - math.pi

    # vector to goal (world frame)
    dx = goal_x - x
    dy = goal_y - y
    dist_to_goal = math.hypot(dx, dy)

    # --------------------------------------------------------------
    # 1) Attractive component (goal seeking)
    # --------------------------------------------------------------
    # Transform goal vector into robot‑centric coordinates
    #   [local_x] =  R(-yaw) * [dx]
    #   [local_y]            [dy]
    cos_y = math.cos(yaw)
    sin_y = math.sin(yaw)
    local_x =  cos_y * dx + sin_y * dy
    local_y = -sin_y * dx + cos_y * dy

    # Normalised attractive direction in robot frame
    if local_x == 0 and local_y == 0:
        attr_dir_x, attr_dir_y = 0.0, 0.0
    else:
        norm = math.hypot(local_x, local_y)
        attr_dir_x = local_x / norm
        attr_dir_y = local_y / norm

    # --------------------------------------------------------------
    # 2) Repulsive component (obstacle avoidance)
    # --------------------------------------------------------------
    scans = env.raycast_scan()                     # [(bearing, distance), ...]
    REPEL_RANGE = 2.0      # meters – only obstacles closer than this matter
    K_REPULSIVE = 0.8      # gain for repulsion strength

    rep_x, rep_y = 0.0, 0.0   # accumulated repulsive vector (robot frame)

    for bearing, distance in scans:
        if distance >= REPEL_RANGE or distance == 6.0:
            continue                     # ignore far or missed beams
        # Influence grows sharply when we get close
        #   f = K * (1/d - 1/R) / d^2   (standard potential‑field repulsion)
        influence = K_REPULSIVE * (1.0 / distance - 1.0 / REPEL_RANGE) / (distance ** 2)
        # Unit vector *away* from the obstacle (opposite of bearing)
        ux = -math.cos(bearing)
        uy = -math.sin(bearing)
        rep_x += influence * ux
        rep_y += influence * uy

    # --------------------------------------------------------------
    # 3) Combine attractive and repulsive fields
    # --------------------------------------------------------------
    # Weight attractive component so that it dominates when no close obstacle
    ATTR_WEIGHT = 1.0
    comb_x = ATTR_WEIGHT * attr_dir_x + rep_x
    comb_y = ATTR_WEIGHT * attr_dir_y + rep_y

    # If the combined vector is near zero (e.g., trapped), fall back to rotating
    # in place toward the goal.
    if math.hypot(comb_x, comb_y) < 1e-3:
        comb_x, comb_y = attr_dir_x, attr_dir_y

    # Desired heading in robot frame
    desired_heading = math.atan2(comb_y, comb_x)   # 0 = straight ahead
    # Angle error relative to current heading (which is robot forward = 0)
    angle_error = wrap_angle(desired_heading)      # already robot‑centric

    # --------------------------------------------------------------
    # 4) Command generation
    # --------------------------------------------------------------
    MAX_SPEED = 1.0          # m/s
    MAX_ANGULAR = 1.0        # rad/s
    KP_ANGLE = 1.5           # proportional gain for heading error

    # Angular velocity – proportional to angle error, clipped
    w = max(-MAX_ANGULAR, min(MAX_ANGULAR, KP_ANGLE * angle_error))

    # Forward speed – reduced when we need to turn sharply or are close to goal
    turn_factor = max(0.0, 1.0 - abs(angle_error) / (math.pi / 2))
    speed = MAX_SPEED * turn_factor

    # Slow down when approaching the goal (linear ramp)
    if dist_to_goal < 2.0:
        speed *= dist_to_goal / 2.0

    # If an obstacle is extremely close directly ahead, back off a little
    # (use the scan data to detect anything within a safety bubble).
    SAFETY_BUBBLE = 0.6   # meters
    front_beams = [d for b, d in scans if abs(b) <= math.radians(30)]
    min_front = min(front_beams) if front_beams else 6.0
    if min_front < SAFETY_BUBBLE:
        # stop forward motion and turn away from the nearest front obstacle
        speed = 0.0
        # turn direction opposite to bearing of the closest front beam
        closest_beam = min(((b, d) for b, d in scans if d == min_front), key=lambda x: x[0])
        w = -math.copysign(MAX_ANGULAR, closest_beam[0])

    v = speed

    # --------------------------------------------------------------
    # 5) Goal check
    # --------------------------------------------------------------
    done = False
    if (dist_to_goal <= MISSION["position_tolerance_m"] and
            abs(wrap_angle(goal_yaw - yaw)) <= MISSION["yaw_tolerance_rad"]):
        v = 0.0
        w = 0.0
        done = True

    return v, w, done


# ========================= [END EDIT REGION] ===============================
```