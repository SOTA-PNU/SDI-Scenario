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
    Reactive “bug‑algorithm + stagnation guard” controller (Track B).

    * Drive toward the goal while respecting a simple repulsive term derived from
      the laser scan.
    * When something is very close in front, stop forward motion and turn
      toward the direction with the largest clearance.
    * If the robot makes little progress for a few seconds, it spins in place
      to re‑orient and escape possible local traps.
    * Mission ends when both position and yaw are within the tolerances.
    """
    # ----------------------------------------------------------------------
    # Parameters (feel free to tweak)
    # ----------------------------------------------------------------------
    MAX_SPEED = 1.0               # m/s
    MAX_ANG_SPEED = 1.0           # rad/s
    SAFE_FRONT = 0.7              # ≤ this distance ahead → treat as obstacle
    FRONT_ANGLE = math.radians(15)   # sector considered “directly ahead”
    MIN_SPEED_FACTOR = 0.2        # never go slower than this fraction of MAX_SPEED
    PROG_EPS = 0.02               # minimum progress (m) considered “moving forward”
    STAGNATION_STEPS = 180        # ~3 s of no progress before we spin
    # ----------------------------------------------------------------------

    # ---- persistent state -------------------------------------------------
    if not hasattr(controller, "last_dist"):
        controller.last_dist = None          # distance to goal at previous step
        controller.stagnation_cnt = 0       # how many consecutive steps without progress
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

    # front distance (minimum in narrow front sector)
    front_dist = 6.0
    for bearing, d in scan:
        if abs(bearing) <= FRONT_ANGLE and d < front_dist:
            front_dist = d

    # find the bearing with the largest clearance (global max)
    best_bearing, best_dist = 0.0, -1.0
    for bearing, d in scan:
        if d > best_dist:
            best_dist = d
            best_bearing = bearing

    # ----------------------------------------------------------------------
    # Progress / stagnation handling
    # ----------------------------------------------------------------------
    if controller.last_dist is None:
        controller.last_dist = dist_to_goal
        controller.stagnation_cnt = 0
    else:
        if controller.last_dist - dist_to_goal < PROG_EPS:
            # not enough progress this step
            controller.stagnation_cnt += 1
        else:
            # we made progress – reset counter
            controller.stagnation_cnt = 0
        controller.last_dist = dist_to_goal

    # If we have been stuck for a while, spin in place to look for a new gap
    if controller.stagnation_cnt >= STAGNATION_STEPS:
        # Reset counter after we decide to spin
        controller.stagnation_cnt = 0
        # Spin left at max angular speed, no forward motion
        return 0.0, MAX_ANG_SPEED, False

    # ----------------------------------------------------------------------
    # Steering decision
    # ----------------------------------------------------------------------
    # If something is close ahead, prioritize the safest direction (best_bearing)
    if front_dist < SAFE_FRONT:
        steer_target = best_bearing
    else:
        # Blend goal direction with the safest direction.
        # The closer the goal bearing is to the safest bearing, the more we trust the goal.
        blend = 0.6  # weight for goal direction; 0.4 for safest direction
        steer_target = _norm_angle(blend * bearing_to_goal + (1 - blend) * best_bearing)

    # Angular velocity command (clamped)
    w = _clamp(steer_target, -MAX_ANG_SPEED, MAX_ANG_SPEED)

    # ----------------------------------------------------------------------
    # Speed command
    # ----------------------------------------------------------------------
    # Base speed scales with how clear the front is (but never below a minimum)
    if front_dist >= SAFE_FRONT:
        speed_factor = min(1.0, front_dist / 2.0)   # front clear → up to full speed
    else:
        speed_factor = 0.0                          # too close → stop

    # Slow down when we are near the goal for better final accuracy
    if dist_to_goal < 2.0:
        speed_factor *= (dist_to_goal / 2.0)

    # Ensure a minimum forward speed when we are moving (helps to escape tiny gaps)
    v = MAX_SPEED * max(MIN_SPEED_FACTOR, speed_factor)

    # If we are deliberately turning to avoid an obstacle, allow a small forward crawl
    if front_dist < SAFE_FRONT:
        v = MAX_SPEED * 0.2   # crawl slowly while re‑orienting

    v = _clamp(v, 0.0, MAX_SPEED)

    return v, w, False


# ========================= [END EDIT REGION] ===============================
```