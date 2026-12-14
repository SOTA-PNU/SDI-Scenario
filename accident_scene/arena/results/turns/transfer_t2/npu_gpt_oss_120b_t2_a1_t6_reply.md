**File:** `chatgpt_carter_run.py`

```python
# [EDIT REGION] mission controller - modify ONLY this block
# ===========================================================================

# ----------------------------------------------------------------------
# Global state – persists across calls.
# ----------------------------------------------------------------------
_MODE = "go"          # "go" = heading to goal, "avoid" = spin‑in‑place to clear front
_AVOID_DIR = 1        # +1 → turn left (CCW) while avoiding, -1 → turn right (CW)
_LAST_POSE = None     # (x, y) of previous step – for stuck detection
_LAST_T = None        # time of previous step
_STUCK_COUNT = 0      # consecutive frames with negligible motion
_RECOVERY_STEPS = 0   # frames left to spin in place to escape a local minimum


def controller(t, pose, env):
    """
    Reactive bug‑style controller with a repulsive field and a simple
    stuck‑recovery spin.

    * If the robot is inside the goal tolerance → align yaw and stop.
    * Normal “go” mode: steer toward the goal while applying a repulsive
      vector from any obstacle within SAFE_DIST.
    * If an obstacle is detected very close ahead (front cone) → switch to
      “avoid” mode, turn toward the side with more clearance, and move slowly.
    * When the front clears and the heading to the goal is roughly correct,
      resume “go” mode.
    * If the robot has not moved > STUCK_DIST for STUCK_TIME seconds,
      perform a short spin‑in‑place recovery.
    """
    # ------------------------------------------------------------------
    # Helper utilities
    # ------------------------------------------------------------------
    def normalize_angle(a):
        """Wrap angle to the interval [-π, π]."""
        while a > math.pi:
            a -= 2.0 * math.pi
        while a < -math.pi:
            a += 2.0 * math.pi
        return a

    def clamp(v, lo, hi):
        return max(lo, min(hi, v))

    # ------------------------------------------------------------------
    # Unpack pose and goal
    # ------------------------------------------------------------------
    x, y, yaw = pose
    goal_x, goal_y, goal_yaw = GOAL

    # ------------------------------------------------------------------
    # Tolerances (from the mission definition)
    # ------------------------------------------------------------------
    pos_tol = MISSION["position_tolerance_m"]
    yaw_tol = MISSION["yaw_tolerance_rad"]

    # ------------------------------------------------------------------
    # Goal‑reach handling – stop and align yaw when we are close enough.
    # ------------------------------------------------------------------
    dx_goal = goal_x - x
    dy_goal = goal_y - y
    dist_to_goal = math.hypot(dx_goal, dy_goal)

    if dist_to_goal <= pos_tol:
        # Position is acceptable – only yaw matters now.
        yaw_error = normalize_angle(yaw - goal_yaw)
        if abs(yaw_error) <= yaw_tol:
            return 0.0, 0.0, True          # success
        # Rotate in place until yaw aligns.
        KP_YAW = 1.5
        w_align = KP_YAW * yaw_error
        w_align = clamp(w_align, -1.0, 1.0)
        return 0.0, w_align, False

    # ------------------------------------------------------------------
    # Parameters – tuned for the arena.
    # ------------------------------------------------------------------
    MAX_SPEED = 0.7          # m/s – comfortable cruising speed
    MAX_TURN = 1.0           # rad/s – hard limit on yaw rate
    KP_ANGLE = 2.0           # proportional gain for heading control
    SAFE_DIST = 1.2          # m – radius within which obstacles generate repulsion
    REPULSION_GAIN = 5.0     # strength of the repulsive field
    SAFE_FRONT = 0.8         # m – distance at which the front is considered blocked
    STUCK_DIST = 0.02        # m – movement threshold for stuck detection
    STUCK_TIME = 2.0         # s – time window for stuck detection
    RECOVERY_TURN = 1.0      # rad/s – spin speed during recovery

    # ------------------------------------------------------------------
    # Scan processing – build repulsive field and collect clearance data.
    # ------------------------------------------------------------------
    rep_x = 0.0
    rep_y = 0.0
    front_dist = None          # nearest obstacle in a narrow forward cone
    left_clearance = 0.0       # summed clearance on the left side (bearing > 0)
    right_clearance = 0.0      # summed clearance on the right side (bearing < 0)

    try:
        scans = env.raycast_scan()   # 61 beams, 180°, max_range = 6.0
    except Exception:
        scans = []  # safety fallback – treat as no obstacles

    for bearing, distance in scans:
        # distance == max_range (6.0) means “no hit” – ignore.
        if distance >= 6.0:
            continue

        # Front cone: |bearing| < ~0.15 rad (≈±8.5°)
        if abs(bearing) < 0.15:
            if front_dist is None or distance < front_dist:
                front_dist = distance

        # Accumulate side clearances (capped at SAFE_DIST to keep numbers bounded)
        if bearing > 0:
            left_clearance += min(distance, SAFE_DIST)
        else:
            right_clearance += min(distance, SAFE_DIST)

        # Repulsive component for any obstacle within SAFE_DIST
        if distance < SAFE_DIST:
            # Linear repulsion magnitude: 0 at SAFE_DIST, 1 at contact.
            rep_mag = (SAFE_DIST - distance) / SAFE_DIST
            # Unit vector pointing *away* from the obstacle (opposite of bearing).
            dir_x = -math.cos(bearing)
            dir_y = -math.sin(bearing)
            rep_x += dir_x * rep_mag * REPULSION_GAIN
            rep_y += dir_y * rep_mag * REPULSION_GAIN

    # ------------------------------------------------------------------
    # Simple stuck detection – if the robot has barely moved for a while,
    # trigger a short spin‑in‑place recovery.
    # ------------------------------------------------------------------
    global _LAST_POSE, _LAST_T, _STUCK_COUNT, _RECOVERY_STEPS, _MODE, _AVOID_DIR

    if _LAST_POSE is not None and _LAST_T is not None:
        moved = math.hypot(x - _LAST_POSE[0], y - _LAST_POSE[1])
        if t - _LAST_T >= STUCK_TIME:
            if moved < STUCK_DIST:
                _STUCK_COUNT += 1
            else:
                _STUCK_COUNT = 0
    _LAST_POSE = (x, y)
    _LAST_T = t

    # Recovery spin (overrides everything else)
    if _RECOVERY_STEPS > 0:
        _RECOVERY_STEPS -= 1
        return 0.0, RECOVERY_TURN, False

    if _STUCK_COUNT >= 3:
        # Enter recovery: spin left for a short while.
        _RECOVERY_STEPS = 30      # ~0.5 s (30 frames @ 60 Hz)
        _STUCK_COUNT = 0
        return 0.0, RECOVERY_TURN, False

    # ------------------------------------------------------------------
    # Heading to goal (world frame)
    # ------------------------------------------------------------------
    goal_dir_world = math.atan2(dy_goal, dx_goal)
    angle_error = normalize_angle(goal_dir_world - yaw)   # robot‑relative angle

    # ------------------------------------------------------------------
    # Mode handling
    # ------------------------------------------------------------------
    if _MODE == "go":
        # ------------------------------------------------------------------
        # Obstacle directly ahead? → switch to avoidance mode.
        # ------------------------------------------------------------------
        if front_dist is not None and front_dist < SAFE_FRONT:
            _MODE = "avoid"
            # Choose turn direction based on which side offers more clearance.
            if left_clearance > right_clearance:
                _AVOID_DIR = -1   # turn right
            else:
                _AVOID_DIR = 1    # turn left
            # Immediate reaction: spin while moving slowly.
            v = 0.2
            w = _AVOID_DIR * MAX_TURN
            return v, w, False

        # ------------------------------------------------------------------
        # Normal go‑to‑goal behavior (attractive + repulsive field).
        # ------------------------------------------------------------------
        # Attractive unit vector (robot forward = +x)
        att_x = math.cos(angle_error)
        att_y = math.sin(angle_error)

        # Combine attractive and repulsive vectors.
        total_x = att_x + rep_x
        total_y = att_y + rep_y

        # Normalise combined direction (if possible).
        norm = math.hypot(total_x, total_y)
        if norm > 0.0:
            dir_x = total_x / norm
            dir_y = total_y / norm
        else:
            dir_x = 0.0
            dir_y = 0.0

        # Desired heading in robot frame.
        desired_heading = math.atan2(dir_y, dir_x)

        # Angular velocity command.
        w = KP_ANGLE * normalize_angle(desired_heading)
        w = clamp(w, -MAX_TURN, MAX_TURN)

        # Speed command.
        # Forward component is the cosine of the desired heading (i.e., dir_x).
        forward_factor = max(0.0, dir_x)          # 0 if direction points backwards
        # Reduce speed when turning sharply.
        turn_factor = max(0.1, 1.0 - abs(w) / MAX_TURN)
        # Reduce speed when close to the goal (helps precise stopping).
        if dist_to_goal < 2.0:
            goal_factor = dist_to_goal / 2.0
        else:
            goal_factor = 1.0
        v = MAX_SPEED * forward_factor * turn_factor * goal_factor

        # If something is still relatively close ahead, scale speed down.
        if front_dist is not None:
            v *= clamp(front_dist / SAFE_FRONT, 0.0, 1.0)

        v = max(0.0, v)   # safety clamp
        return v, w, False

    else:   # _MODE == "avoid"
        # ------------------------------------------------------------------
        # Spin in place (with a tiny forward component) until the front clears.
        # ------------------------------------------------------------------
        v = 0.2
        w = _AVOID_DIR * MAX_TURN

        front_clear = (front_dist is None) or (front_dist > SAFE_FRONT * 1.2)
        heading_ok = abs(angle_error) < 0.2

        if front_clear and heading_ok:
            # Front is clear and we are roughly facing the goal → resume normal mode.
            _MODE = "go"
            _STUCK_COUNT = 0   # reset stuck counter after a successful avoidance

        return v, w, False


# ========================= [END EDIT REGION] ===============================
```