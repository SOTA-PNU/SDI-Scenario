
# -------------------------------------------------------------------------
# Design summary (controller):
#   * Deterministic, uses only the `math` module.
#   * Implements a simple potential‑field style reactive planner:
#       - Attractive unit vector pointing to the goal.
#       - Repulsive vectors from obstacles detected by `env.raycast_scan`.
#   * Desired heading = atan2(attractive + weighted repulsion).
#   * Forward speed is scaled down when the heading error is large or when an
#     obstacle is very close in front.
#   * Stops and signals `done` when within both position and yaw tolerances.
#   * No randomness, no file I/O, no external imports.
# -------------------------------------------------------------------------

# ---------- Helper functions (local to this file) ----------
def _wrap_angle(angle):
    """Wrap angle to [-π, π]."""
    while angle <= -math.pi:
        angle += 2 * math.pi
    while angle > math.pi:
        angle -= 2 * math.pi
    return angle


def _clamp(val, lo, hi):
    """Clamp `val` to the interval [lo, hi]."""
    return max(lo, min(hi, val))

# ---------- Controller parameters ----------
_MAX_SPEED = 1.0               # m/s, nominal forward speed
_MIN_SPEED = 0.0               # m/s, never go backwards
_MAX_ANGULAR = 1.5             # rad/s, max yaw rate
_KP_ANGLE = 2.0                # proportional gain for heading error
_REPULSION_RANGE = 1.5         # m, distance within which obstacles repel
_REPULSION_WEIGHT = 2.0        # weight of repulsive component
_ATTRACTION_WEIGHT = 1.0       # weight of attractive component
_FRONT_CONE_RAD = math.radians(30)   # rad, half‑angle of forward safety cone
_SAFE_FRONT_DIST = 0.8         # m, if an obstacle is closer, we slow down
_GOAL_SLOW_DIST = 1.0          # m, start slowing when within this distance


def controller(t, pose, env):
    """
    Reactive controller for the ACCIDENT ARENA mission.

    Arguments:
        t   – simulation time (seconds)
        pose – (x, y, yaw) of the robot chassis (world frame)
        env – harness handle providing raycast_scan()

    Returns:
        (v, w, done) where
            v    – forward velocity command [m/s]
            w    – yaw rate command [rad/s]
            done – True when the robot has reached the goal within tolerances
    """
    # Unpack pose and goal
    x, y, yaw = pose
    goal_x, goal_y, goal_yaw = GOAL

    # -----------------------------------------------------------------
    # 1. Compute distance and heading to the goal (attractive component)
    # -----------------------------------------------------------------
    dx = goal_x - x
    dy = goal_y - y
    distance_to_goal = math.hypot(dx, dy)

    if distance_to_goal > 0.0:
        att_x = dx / distance_to_goal
        att_y = dy / distance_to_goal
    else:
        att_x = att_y = 0.0

    # -----------------------------------------------------------------
    # 2. Gather obstacle information from raycast_scan
    # -----------------------------------------------------------------
    try:
        scans = env.raycast_scan()
    except Exception:
        # If the environment misbehaves, treat as no obstacles.
        scans = []

    # Repulsive contribution (vector sum)
    rep_x = 0.0
    rep_y = 0.0
    min_front_dist = None  # for safety cone check

    for bearing, dist in scans:
        # Treat max_range (6.0) as "no hit"
        if dist >= 6.0:
            continue

        # Record the closest obstacle in the forward cone
        if abs(bearing) <= _FRONT_CONE_RAD:
            if (min_front_dist is None) or (dist < min_front_dist):
                min_front_dist = dist

        # Only consider obstacles within the repulsion range
        if dist > _REPULSION_RANGE:
            continue

        # Repulsion magnitude grows linearly as we get closer
        mag = (_REPULSION_RANGE - dist) / _REPULSION_RANGE  # 0..1
        # Direction away from the obstacle (opposite of bearing)
        rep_x += -math.cos(bearing) * mag
        rep_y += -math.sin(bearing) * mag

    # -----------------------------------------------------------------
    # 3. Combine attractive and repulsive vectors to obtain a desired heading
    # -----------------------------------------------------------------
    total_x = _ATTRACTION_WEIGHT * att_x + _REPULSION_WEIGHT * rep_x
    total_y = _ATTRACTION_WEIGHT * att_y + _REPULSION_WEIGHT * rep_y

    # Fallback: if total vector is zero (unlikely), just head to goal
    if total_x == 0.0 and total_y == 0.0:
        total_x, total_y = att_x, att_y

    desired_angle = math.atan2(total_y, total_x)
    heading_error = _wrap_angle(desired_angle - yaw)

    # -----------------------------------------------------------------
    # 4. Determine forward speed (v)
    # -----------------------------------------------------------------
    # Base speed scales down with large heading errors
    speed_factor = max(0.0, 1.0 - abs(heading_error) / (math.pi / 2))
    v = _MAX_SPEED * speed_factor

    # Slow down when we are close to the goal
    if distance_to_goal < _GOAL_SLOW_DIST:
        v = _clamp(v, _MIN_SPEED, _MAX_SPEED * (distance_to_goal / _GOAL_SLOW_DIST))

    # If an obstacle is very close in front, reduce speed aggressively
    if min_front_dist is not None and min_front_dist < _SAFE_FRONT_DIST:
        # If the obstacle is extremely close, stop completely; otherwise, crawl
        v = min(v, 0.2)

    # -----------------------------------------------------------------
    # 5. Determine angular speed (w)
    # -----------------------------------------------------------------
    w = _clamp(_KP_ANGLE * heading_error, -_MAX_ANGULAR, _MAX_ANGULAR)

    # -----------------------------------------------------------------
    # 6. Check termination condition (goal reached)
    # -----------------------------------------------------------------
    pos_tolerance = MISSION["position_tolerance_m"]
    yaw_tolerance = MISSION["yaw_tolerance_rad"]

    if (distance_to_goal <= pos_tolerance) and (abs(_wrap_angle(goal_yaw - yaw)) <= yaw_tolerance):
        # Goal satisfied – stop and signal done
        v = 0.0
        w = 0.0
        done = True
    else:
        done = False

    return v, w, done
