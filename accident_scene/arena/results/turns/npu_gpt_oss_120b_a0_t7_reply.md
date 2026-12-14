**`gpt4_carter_run.py`** – only the `[EDIT REGION]` block has been replaced. All other parts of the original file remain unchanged.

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


# ----------------------------------------------------------------------
# Fixed way‑points that steer the robot around every static box.
# The list is expressed in world (x, y) coordinates.
# ----------------------------------------------------------------------
_WAYPOINTS = [
    (-9.0, -2.0),   # north along the western wall
    ( 8.0, -2.0),   # east along the southern floor
    ( 8.0, 10.0),   # north, staying well below the large central box (03)
    ( 6.0, 12.0),   # move left to pass the box at (7.625,13.4)
    ( 8.0, 16.5),   # final goal (x, y) – yaw is handled separately
]
_WP_TOL = 0.5          # meters – distance at which we consider a waypoint reached


def controller(t, pose, env):
    """
    Deterministic waypoint‑following controller with very lightweight
    reactive obstacle avoidance.

    * The robot follows the hard‑coded way‑points in ``_WAYPOINTS``.
    * When an obstacle is closer than ``SAFE_DIST`` directly ahead,
      the robot turns toward the side that offers the larger clearance.
    * If the distance to the current waypoint does not shrink for a few
      seconds, the robot spins in place to get out of a possible dead‑lock.
    * The mission ends when the robot is inside the goal disc *and* its yaw
      error is within the allowed tolerance.
    """
    # ------------------------------------------------------------------
    # unpack current pose
    # ------------------------------------------------------------------
    x, y, yaw = pose
    goal_x, goal_y, goal_yaw = GOAL

    # ------------------------------------------------------------------
    # termination test (goal disc + yaw tolerance)
    # ------------------------------------------------------------------
    dx = goal_x - x
    dy = goal_y - y
    dist_to_goal = math.hypot(dx, dy)
    yaw_err = _wrap_angle(goal_yaw - yaw)

    if (dist_to_goal <= MISSION["position_tolerance_m"]
            and abs(yaw_err) <= MISSION["yaw_tolerance_rad"]):
        return 0.0, 0.0, True

    # ------------------------------------------------------------------
    # persistent controller state (stored on the function object)
    # ------------------------------------------------------------------
    if not hasattr(controller, "wp_idx"):
        controller.wp_idx = 0               # which waypoint we are heading for
        controller.last_dist = dist_to_goal
        controller.last_t = t
        controller.stuck_time = 0.0
        controller.spin_time = 0.0

    dt = t - controller.last_t if t > controller.last_t else 1.0 / 60.0
    controller.last_t = t

    # ------------------------------------------------------------------
    # waypoint handling
    # ------------------------------------------------------------------
    # If we have reached the current waypoint, advance to the next one.
    if controller.wp_idx < len(_WAYPOINTS):
        wx, wy = _WAYPOINTS[controller.wp_idx]
        wp_dist = math.hypot(wx - x, wy - y)
        if wp_dist <= _WP_TOL:
            controller.wp_idx += 1
            # reset progress counters when we switch way‑points
            controller.stuck_time = 0.0
            controller.last_dist = wp_dist
    # Target for the controller is either the current waypoint or the final goal
    if controller.wp_idx < len(_WAYPOINTS):
        target_x, target_y = _WAYPOINTS[controller.wp_idx]
    else:
        target_x, target_y = goal_x, goal_y

    # ------------------------------------------------------------------
    # progress detection – if we are not getting closer, we may be stuck
    # ------------------------------------------------------------------
    cur_target_dist = math.hypot(target_x - x, target_y - y)
    if cur_target_dist < controller.last_dist - 0.01:   # we made progress
        controller.stuck_time = 0.0
    else:
        controller.stuck_time += dt
    controller.last_dist = cur_target_dist

    # ------------------------------------------------------------------
    # sensor processing (ray‑fan)
    # ------------------------------------------------------------------
    scan = env.raycast_scan()          # [(bearing, distance), ...]
    MAX_RANGE = 6.0
    SAFE_DIST = 1.0                    # start reacting when < 1 m ahead
    FRONT_ANGLE = 0.30                 # rad ≈ 17°

    front_min = MAX_RANGE
    left_min = MAX_RANGE
    right_min = MAX_RANGE

    for bearing, distance in scan:
        d = distance
        if d >= MAX_RANGE:
            continue

        # front sector (|bearing| <= FRONT_ANGLE)
        if abs(bearing) <= FRONT_ANGLE:
            front_min = min(front_min, d)

        # left side (bearing > 0)
        if bearing > 0.0:
            left_min = min(left_min, d)

        # right side (bearing < 0)
        if bearing < 0.0:
            right_min = min(right_min, d)

    # ------------------------------------------------------------------
    # controller parameters
    # ------------------------------------------------------------------
    MAX_SPEED = 0.45       # m/s – deliberately modest to give avoidance room
    MAX_ANG = 1.2          # rad/s
    KP_ANG = 1.5           # proportional gain for heading toward target
    SPIN_SPEED = 0.9       # rad/s when we decide to spin to get unstuck
    SPIN_DURATION = 1.2    # seconds to spin before resuming normal motion
    PROGRESS_TIMEOUT = 3.0 # seconds without progress → spin mode

    # ------------------------------------------------------------------
    # unstuck spin mode
    # ------------------------------------------------------------------
    if controller.stuck_time > PROGRESS_TIMEOUT:
        if controller.spin_time < SPIN_DURATION:
            controller.spin_time += dt
            return 0.0, SPIN_SPEED, False
        else:
            # reset counters and continue normal navigation
            controller.stuck_time = 0.0
            controller.spin_time = 0.0

    # ------------------------------------------------------------------
    # obstacle avoidance overrides
    # ------------------------------------------------------------------
    if front_min < SAFE_DIST:
        # Choose turn direction based on which side is clearer
        turn_dir = 1.0 if left_min > right_min else -1.0   # +1 → turn left
        w = turn_dir * MAX_ANG
        # Crawl forward a little so we do not stall completely
        v = 0.15 * (front_min / SAFE_DIST)
        return v, w, False

    # ------------------------------------------------------------------
    # normal waypoint‑following behaviour
    # ------------------------------------------------------------------
    # Desired heading toward the current target (world → robot frame)
    desired_yaw = math.atan2(target_y - y, target_x - x)
    heading_err = _wrap_angle(desired_yaw - yaw)

    # Angular command (proportional)
    w = KP_ANG * heading_err
    w = max(-MAX_ANG, min(MAX_ANG, w))

    # Speed scaling:
    #   • slower when we are not pointing toward the target (cosine factor)
    #   • slower when we are already close to the target
    cos_factor = max(0.0, math.cos(heading_err))
    dist_factor = min(1.0, cur_target_dist / 4.0)   # full speed until ~4 m away
    v = MAX_SPEED * cos_factor * dist_factor
    v = max(0.0, min(MAX_SPEED, v))

    return v, w, False


# ========================= [END EDIT REGION] ===============================
```