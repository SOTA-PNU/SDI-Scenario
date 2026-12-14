**`gpt4_carter_run.py`** – only the `[EDIT REGION]` block has been replaced. All other lines of the original file are left untouched.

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
    Bug‑style navigation:

    * Drive toward the goal with a proportional heading controller.
    * If an obstacle is detected within a short distance in front,
      turn toward the side that offers the larger clearance.
    * If the robot makes no progress toward the goal for a few seconds,
      spin in place to “unstick” itself.
    * Stop when inside the goal disc **and** the yaw error is within tolerance.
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
    # persistent state (stored on the function object)
    # ------------------------------------------------------------------
    if not hasattr(controller, "last_dist"):
        controller.last_dist = dist_to_goal
        controller.last_t = t
        controller.stuck_time = 0.0
        controller.search_mode = False

    dt = t - controller.last_t if t > controller.last_t else 1.0 / 60.0

    # progress detection – if distance hasn't decreased noticeably, count as stuck
    if dist_to_goal < controller.last_dist - 0.02:          # made some progress
        controller.stuck_time = 0.0
        controller.search_mode = False
    else:
        controller.stuck_time += dt

    controller.last_dist = dist_to_goal
    controller.last_t = t

    # ------------------------------------------------------------------
    # sensor processing
    # ------------------------------------------------------------------
    scan = env.raycast_scan()          # [(bearing, distance), ...]
    MAX_RANGE = 6.0
    SAFE_DIST = 0.9                     # start reacting when something < 0.9 m ahead

    front_min = MAX_RANGE
    left_min = MAX_RANGE
    right_min = MAX_RANGE

    for bearing, distance in scan:
        d = distance
        if d >= MAX_RANGE:
            continue

        # front sector: ±15° (≈0.262 rad)
        if abs(bearing) <= 0.262:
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
    MAX_SPEED = 1.0          # m/s
    MAX_ANG = 1.2            # rad/s
    KP_ANG = 1.3             # proportional gain for heading error
    PROGRESS_TIMEOUT = 2.5   # seconds without progress before entering search mode

    # ------------------------------------------------------------------
    # search mode – robot is stuck, spin in place
    # ------------------------------------------------------------------
    if controller.stuck_time > PROGRESS_TIMEOUT:
        controller.search_mode = True

    if controller.search_mode:
        # spin left slowly, no forward motion
        v = 0.0
        w = MAX_ANG * 0.6
        return v, w, False

    # ------------------------------------------------------------------
    # normal navigation
    # ------------------------------------------------------------------
    # Desired heading toward the goal (world → robot frame)
    desired_yaw = math.atan2(dy, dx)
    heading_err = _wrap_angle(desired_yaw - yaw)

    # ------------------------------------------------------------------
    # obstacle handling
    # ------------------------------------------------------------------
    if front_min < SAFE_DIST:
        # Obstacle too close ahead – turn toward the side with larger clearance
        turn_dir = 1.0 if left_min > right_min else -1.0   # +1 → turn left
        w = turn_dir * MAX_ANG
        # Move very slowly forward just to keep the controller alive
        v = 0.15 * (front_min / SAFE_DIST)
    else:
        # No immediate obstacle → head toward goal
        w = KP_ANG * heading_err
        w = max(-MAX_ANG, min(MAX_ANG, w))

        # Speed scaling:
        #   • slower when not pointing toward the goal (cosine factor)
        #   • slower when we are already close to the goal
        #   • limited by max speed
        cos_factor = max(0.0, math.cos(heading_err))
        goal_factor = min(1.0, dist_to_goal / 5.0)   # full speed until ~5 m away
        v = MAX_SPEED * cos_factor * goal_factor
        v = max(0.0, min(MAX_SPEED, v))

    return v, w, False


# ========================= [END EDIT REGION] ===============================
```