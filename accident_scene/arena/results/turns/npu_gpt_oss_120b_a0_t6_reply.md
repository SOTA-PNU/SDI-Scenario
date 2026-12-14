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


def controller(t, pose, env):
    """
    Simple bug‑style navigation:

    1. **Go‑to‑goal** – drive toward the goal with a proportional heading
       controller while the way ahead is clear.
    2. **Avoidance** – when something is closer than ``SAFE_DIST`` in the
       forward sector, turn toward the side that offers the larger clearance
       (left/right) and move forward very slowly.
    3. **Unstuck** – if the distance to the goal does not shrink for a few
       seconds, spin in place for a short while to break out of possible loops.
    4. **Terminate** – stop (``done=True``) when inside the goal disc *and* the
       yaw error is within the allowed tolerance.
    """
    # ------------------------------------------------------------------
    # unpack current pose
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
        controller.avoid_mode = False
        controller.spin_time = 0.0

    dt = t - controller.last_t if t > controller.last_t else 1.0 / 60.0

    # ------------------------------------------------------------------
    # detect lack of progress (used for unstuck behaviour)
    # ------------------------------------------------------------------
    if dist_to_goal < controller.last_dist - 0.02:   # we made noticeable progress
        controller.stuck_time = 0.0
    else:
        controller.stuck_time += dt

    controller.last_dist = dist_to_goal
    controller.last_t = t

    # ------------------------------------------------------------------
    # sensor processing
    # ------------------------------------------------------------------
    scan = env.raycast_scan()          # [(bearing, distance), ...]
    MAX_RANGE = 6.0
    SAFE_DIST = 0.8                    # start reacting when < 0.8 m ahead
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
    MAX_SPEED = 1.0          # m/s
    MAX_ANG = 1.2            # rad/s
    KP_GOAL = 1.4            # proportional gain for heading toward goal
    SPIN_SPEED = 0.9         # rad/s when we decide to spin to unstuck
    SPIN_DURATION = 1.5      # seconds to spin before resuming normal mode
    PROGRESS_TIMEOUT = 3.0   # seconds without progress → enter spin mode

    # ------------------------------------------------------------------
    # unstuck spin mode (triggered when we have been stuck too long)
    # ------------------------------------------------------------------
    if controller.stuck_time > PROGRESS_TIMEOUT:
        # spin left for a short, fixed period
        if controller.spin_time < SPIN_DURATION:
            controller.spin_time += dt
            v = 0.0
            w = SPIN_SPEED
            return v, w, False
        else:
            # reset counters and fall back to normal navigation
            controller.stuck_time = 0.0
            controller.spin_time = 0.0
            controller.avoid_mode = False

    # ------------------------------------------------------------------
    # obstacle avoidance mode
    # ------------------------------------------------------------------
    if front_min < SAFE_DIST:
        # we are too close to something ahead → switch to avoidance
        controller.avoid_mode = True

    if controller.avoid_mode:
        # Choose turn direction based on which side is clearer
        # left_min > right_min  → turn left (positive w)
        turn_dir = 1.0 if left_min > right_min else -1.0
        w = turn_dir * MAX_ANG
        # crawl forward a little so the robot does not stall completely
        v = 0.15 * (front_min / SAFE_DIST)
        # Exit avoidance once the front becomes clear again
        if front_min >= SAFE_DIST:
            controller.avoid_mode = False
        return v, w, False

    # ------------------------------------------------------------------
    # normal go‑to‑goal behaviour
    # ------------------------------------------------------------------
    # Desired heading (world → robot frame)
    desired_yaw = math.atan2(dy, dx)
    heading_err = _wrap_angle(desired_yaw - yaw)

    # Angular command – proportional to heading error, clamped
    w = KP_GOAL * heading_err
    w = max(-MAX_ANG, min(MAX_ANG, w))

    # Speed command – scale with how well we are facing the goal and with
    # remaining distance (slow down when we are near the goal)
    cos_factor = max(0.0, math.cos(heading_err))
    dist_factor = min(1.0, dist_to_goal / 5.0)   # full speed until ~5 m away
    v = MAX_SPEED * cos_factor * dist_factor
    v = max(0.0, min(MAX_SPEED, v))

    return v, w, False


# ========================= [END EDIT REGION] ===============================
```