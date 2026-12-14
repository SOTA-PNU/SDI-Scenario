```python
# [EDIT REGION] mission controller - modify ONLY this block
# ===========================================================================


def _wrap_angle(a):
    """Wrap angle to the interval [-π, π]."""
    while a > math.pi:
        a -= 2.0 * math.pi
    while a < -math.pi:
        a += 2.0 * math.pi
    return a


def controller(t, pose, env):
    """
    Goal‑directed proportional controller with lightweight reactive
    obstacle avoidance and a simple “stuck” detector.

    * Drive toward the goal while turning away from close obstacles.
    * If the robot stays almost motionless for >2 s, spin in place to
      break out of a dead‑lock.
    * Stop when inside the goal disc and yaw is within tolerance.
    """
    # ------------------------------------------------------------------
    # unpack current state
    # ------------------------------------------------------------------
    x, y, yaw = pose
    goal_x, goal_y, goal_yaw = GOAL

    # ------------------------------------------------------------------
    # termination test
    # ------------------------------------------------------------------
    dx = goal_x - x
    dy = goal_y - y
    dist_to_goal = math.hypot(dx, dy)
    yaw_err = _wrap_angle(goal_yaw - yaw)

    if (dist_to_goal <= MISSION["position_tolerance_m"]
            and abs(yaw_err) <= MISSION["yaw_tolerance_rad"]):
        return 0.0, 0.0, True

    # ------------------------------------------------------------------
    # simple stuck detection (helps if we get caught on a box)
    # ------------------------------------------------------------------
    if not hasattr(controller, "last_pose"):
        controller.last_pose = pose
        controller.last_t = t
        controller.stuck_time = 0.0

    dt = t - controller.last_t if t > controller.last_t else 1.0 / 60.0
    moved = math.hypot(x - controller.last_pose[0], y - controller.last_pose[1])

    if moved < 0.01:                     # < 1 cm movement in this step
        controller.stuck_time += dt
    else:
        controller.stuck_time = 0.0

    controller.last_pose = pose
    controller.last_t = t

    # ------------------------------------------------------------------
    # sensor processing – compute a repulsion term from the ray fan
    # ------------------------------------------------------------------
    scan = env.raycast_scan()            # [(bearing, distance), ...]
    MAX_RANGE = 6.0
    SAFE_DIST = 1.2                      # distance at which we start reacting

    # repulsion accumulator (angular, positive = turn left)
    repulsion = 0.0

    # also keep the closest distance straight ahead (|bearing| <= 30°)
    front_min = MAX_RANGE

    for bearing, distance in scan:
        d = distance
        # limit to max range (unhit beams)
        if d >= MAX_RANGE:
            continue

        # repulsion grows the closer we are (linear inside SAFE_DIST)
        if d < SAFE_DIST:
            strength = (SAFE_DIST - d) / SAFE_DIST
            # bearing >0 means obstacle on the left → we need to turn right
            # therefore contribution is -bearing * strength
            repulsion -= bearing * strength

        # front sector (±30° ≈ 0.523 rad)
        if abs(bearing) <= 0.523:
            front_min = min(front_min, d)

    # ------------------------------------------------------------------
    # controller parameters
    # ------------------------------------------------------------------
    MAX_SPEED = 0.8          # m/s
    MAX_ANG = 1.0            # rad/s
    KP_GOAL = 1.2            # gain for heading toward goal
    KP_REP = 1.0             # gain for obstacle repulsion

    # ------------------------------------------------------------------
    # heading toward the goal (bearing relative to current heading)
    # ------------------------------------------------------------------
    desired_yaw = math.atan2(dy, dx)
    bearing_to_goal = _wrap_angle(desired_yaw - yaw)

    # ------------------------------------------------------------------
    # combine goal heading and repulsion
    # ------------------------------------------------------------------
    w = KP_GOAL * bearing_to_goal + KP_REP * repulsion

    # ------------------------------------------------------------------
    # speed modulation
    # ------------------------------------------------------------------
    if front_min < SAFE_DIST:
        # something close ahead – slow down dramatically
        v = 0.15 * (front_min / SAFE_DIST)   # 0 → 0.15 m/s
    else:
        # normal forward speed, reduced when we are not pointing at the goal
        speed_factor = max(0.0, math.cos(bearing_to_goal))
        v = MAX_SPEED * speed_factor * min(1.0, dist_to_goal / 5.0)

    # ------------------------------------------------------------------
    # stuck handling – if we have been stuck for >2 s, spin in place
    # ------------------------------------------------------------------
    if controller.stuck_time > 2.0:
        w = MAX_ANG          # turn left
        v = 0.0

    # ------------------------------------------------------------------
    # clamp commands
    # ------------------------------------------------------------------
    w = max(-MAX_ANG, min(MAX_ANG, w))
    v = max(0.0, min(MAX_SPEED, v))

    return v, w, False


# ========================= [END EDIT REGION] ===============================
```