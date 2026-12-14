```python
# [EDIT REGION] mission controller - modify ONLY this block
# ===========================================================================


def _norm_angle(a):
    """Wrap angle to the interval [-π, π]."""
    while a > math.pi:
        a -= 2.0 * math.pi
    while a < -math.pi:
        a += 2.0 * math.pi
    return a


def _clamp(v, lo, hi):
    """Clamp *v* to the range [lo, hi]."""
    return max(lo, min(hi, v))


def controller(t, pose, env):
    """
    Conservative bug‑algorithm controller (Track B).

    * Drive toward the goal while keeping a safe distance from anything
      detected in the laser scan.
    * If something is too close directly ahead, stop forward motion and turn
      away from the closest obstacle.
    * When the robot makes no measurable progress toward the goal for a few
      seconds, spin in place to look for a new opening.
    * Mission ends when both position and yaw are inside the tolerances.
    """
    # ----------------------------------------------------------------------
    # Tunable parameters (feel free to adjust)
    # ----------------------------------------------------------------------
    MAX_SPEED = 0.8               # m/s – keep it modest to avoid overshoot
    MAX_ANG_SPEED = 0.8           # rad/s
    SAFE_FRONT = 0.6              # ≤ this distance ahead → treat as immediate obstacle
    FRONT_ANGLE = math.radians(15)   # sector considered “directly ahead”
    SIDE_ANGLE = math.radians(80)    # approximate left/right side bearings
    MIN_SPEED_FACTOR = 0.2        # never go slower than this fraction of MAX_SPEED
    PROG_EPS = 0.02               # minimal progress (metres) considered “moving”
    STAGNATION_STEPS = 180        # ~3 s without progress → spin
    # ----------------------------------------------------------------------

    # ---- persistent state -------------------------------------------------
    if not hasattr(controller, "last_dist"):
        controller.last_dist = None          # distance to goal at previous step
        controller.stagnation_cnt = 0       # consecutive steps without progress
    # ----------------------------------------------------------------------

    x, y, yaw = pose
    goal_x, goal_y, goal_yaw = GOAL

    # ----- vector to goal (world frame) ------------------------------------
    dx = goal_x - x
    dy = goal_y - y
    dist_to_goal = math.hypot(dx, dy)
    goal_dir_world = math.atan2(dy, dx)
    bearing_to_goal = _norm_angle(goal_dir_world - yaw)   # relative to robot heading

    # ----- termination ------------------------------------------------------
    if (dist_to_goal <= MISSION["position_tolerance_m"] and
            abs(_norm_angle(goal_yaw - yaw)) <= MISSION["yaw_tolerance_rad"]):
        # reset persistent vars for a clean next run
        controller.last_dist = None
        controller.stagnation_cnt = 0
        return 0.0, 0.0, True

    # ----- laser scan -------------------------------------------------------
    scan = env.raycast_scan()          # 61 beams, 180°, max_range = 6.0

    # ----- analyse scan -----------------------------------------------------
    front_min = 6.0                     # closest distance in the narrow front sector
    front_closest_bearing = 0.0
    left_max = -1.0                     # best (largest) distance on the left side
    right_max = -1.0                    # best distance on the right side

    for bearing, dist in scan:
        # front sector (for emergency stop / obstacle avoidance)
        if abs(bearing) <= FRONT_ANGLE and dist < front_min:
            front_min = dist
            front_closest_bearing = bearing

        # left side (positive bearings up to SIDE_ANGLE)
        if 0.0 < bearing <= SIDE_ANGLE and dist > left_max:
            left_max = dist

        # right side (negative bearings down to -SIDE_ANGLE)
        if -SIDE_ANGLE <= bearing < 0.0 and dist > right_max:
            right_max = dist

    # If no left/right reading was found (unlikely) treat them as clear
    if left_max < 0.0:
        left_max = 6.0
    if right_max < 0.0:
        right_max = 6.0

    # ----------------------------------------------------------------------
    # Stagnation detection – if we are not getting closer to the goal,
    # start spinning in place to re‑orient.
    # ----------------------------------------------------------------------
    if controller.last_dist is None:
        controller.last_dist = dist_to_goal
        controller.stagnation_cnt = 0
    else:
        if controller.last_dist - dist_to_goal < PROG_EPS:
            controller.stagnation_cnt += 1
        else:
            controller.stagnation_cnt = 0
        controller.last_dist = dist_to_goal

    if controller.stagnation_cnt >= STAGNATION_STEPS:
        # Reset counter and spin left at max angular speed.
        controller.stagnation_cnt = 0
        return 0.0, MAX_ANG_SPEED, False

    # ----------------------------------------------------------------------
    # Decide angular velocity
    # ----------------------------------------------------------------------
    if front_min < SAFE_FRONT:
        # Too close in front – turn away from the *closest* obstacle.
        # Desired turn is opposite to the bearing of the closest point.
        desired_yaw = -front_closest_bearing
        w = _clamp(desired_yaw, -MAX_ANG_SPEED, MAX_ANG_SPEED)
        v = 0.0                     # stop forward motion while re‑orienting
        return v, w, False

    # No immediate front obstacle – combine goal heading with a side‑clearance bias.
    # Bias: if left side is clearer than right, add a small left turn, and vice‑versa.
    side_bias = 0.3 * (right_max - left_max)   # positive → turn right, negative → turn left
    steer = bearing_to_goal + side_bias
    w = _clamp(steer, -MAX_ANG_SPEED, MAX_ANG_SPEED)

    # ----------------------------------------------------------------------
    # Decide forward speed
    # ----------------------------------------------------------------------
    # Base speed scales with how clear the front is (but never below a minimum).
    if front_min >= SAFE_FRONT:
        # The farther the nearest front obstacle, the faster we may go.
        speed_factor = min(1.0, front_min / 2.0)   # front_min >= 0.6 → factor ≤ 1
    else:
        speed_factor = 0.0

    # Slow down when we are close to the goal for finer positioning.
    if dist_to_goal < 2.0:
        speed_factor *= (dist_to_goal / 2.0)

    # Ensure we keep at least a minimal crawl speed when we are moving.
    speed_factor = max(MIN_SPEED_FACTOR, speed_factor)

    v = MAX_SPEED * speed_factor
    v = _clamp(v, 0.0, MAX_SPEED)

    return v, w, False


# ========================= [END EDIT REGION] ===============================
```