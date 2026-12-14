```python
# [EDIT REGION] mission controller - modify ONLY this block
# ===========================================================================

def _normalize_angle(angle):
    """Wrap angle to the interval [-π, π]."""
    while angle > math.pi:
        angle -= 2.0 * math.pi
    while angle < -math.pi:
        angle += 2.0 * math.pi
    return angle


def controller(t, pose, env):
    """Bug‑style navigation with a simple wall‑following fallback.

    The robot drives straight toward the goal while the forward 180° ray‑cast is
    clear.  When something is detected within ``SAFE_FRONT`` it switches to a
    wall‑following mode that hugs the side (left or right) with the larger
    clearance.  Once the direct line to the goal becomes clear again the robot
    returns to the go‑to‑goal mode.  Upon reaching the goal disc it aligns its
    yaw and finishes.
    """
    # ------------------------------------------------------------------
    # 1️⃣  Persistent state (initialise on first call)
    # ------------------------------------------------------------------
    if not hasattr(controller, "mode"):
        controller.mode = "go_to_goal"   # "go_to_goal" | "wall_follow"
        controller.follow_dir = 1        # 1 → keep wall on left, -1 → keep wall on right

    # ------------------------------------------------------------------
    # 2️⃣  Pose & goal geometry
    # ------------------------------------------------------------------
    x, y, yaw = pose
    goal_x, goal_y, goal_yaw = GOAL

    dx = goal_x - x
    dy = goal_y - y
    distance_to_goal = math.hypot(dx, dy)
    target_angle = math.atan2(dy, dx)                     # world‑frame bearing
    angle_error = _normalize_angle(target_angle - yaw)    # robot‑frame error

    # ------------------------------------------------------------------
    # 3️⃣  Goal‑arrival test (position + yaw)
    # ------------------------------------------------------------------
    pos_tol = MISSION["position_tolerance_m"]
    yaw_tol = MISSION["yaw_tolerance_rad"]
    if distance_to_goal <= pos_tol:
        yaw_err = _normalize_angle(goal_yaw - yaw)
        if abs(yaw_err) <= yaw_tol:
            return 0.0, 0.0, True            # success
        # rotate in place to align yaw
        w = 1.0 * math.tanh(2.0 * yaw_err)
        return 0.0, w, False

    # ------------------------------------------------------------------
    # 4️⃣  Sensor scan processing
    # ------------------------------------------------------------------
    scans = env.raycast_scan()   # [(bearing, distance), ...]

    # minimum distance in a bearing interval
    def min_dist(b_min, b_max):
        d = 6.0
        for bearing, dist in scans:
            if b_min <= bearing <= b_max and dist < d:
                d = dist
        return d

    # distance at a specific bearing (nearest beam)
    def dist_at(bearing_target):
        best = 6.0
        best_diff = float('inf')
        for bearing, dist in scans:
            diff = abs(_normalize_angle(bearing - bearing_target))
            if diff < best_diff:
                best_diff = diff
                best = dist
        return best

    # front sector (±30°)
    front_min = min_dist(-math.pi / 6, math.pi / 6)
    # left side sector (+60° … +90°)
    left_min = min_dist(math.pi / 3, math.pi / 2)
    # right side sector (‑90° … ‑60°)
    right_min = min_dist(-math.pi / 2, -math.pi / 3)

    # distance straight toward the goal (bearing = angle_error)
    goal_dir_dist = dist_at(angle_error)

    # ------------------------------------------------------------------
    # 5️⃣  Tunable parameters (constants)
    # ------------------------------------------------------------------
    MAX_SPEED   = 0.8    # [m/s] nominal forward speed
    MAX_ANGULAR = 1.0    # [rad/s] max yaw rate
    SAFE_FRONT  = 0.9    # [m] distance considered “blocked” ahead
    KP_ANGLE    = 1.5    # gain for heading error
    KP_SIDE     = 2.0    # gain for wall‑following side‑distance error
    TARGET_SIDE = 0.7    # desired distance to the wall we follow (m)
    WALL_SPEED  = 0.3    # forward speed while wall‑following

    # ------------------------------------------------------------------
    # 6️⃣  State machine
    # ------------------------------------------------------------------
    if controller.mode == "go_to_goal":
        # --------------------------------------------------------------
        # Obstacle directly ahead? → switch to wall‑following
        # --------------------------------------------------------------
        if front_min < SAFE_FRONT:
            # Choose the side with the larger clearance.
            if left_min > right_min:
                controller.follow_dir = 1   # keep wall on left, turn left
            else:
                controller.follow_dir = -1  # keep wall on right, turn right
            controller.mode = "wall_follow"
            # Rotate in place to start hugging the chosen side.
            v = 0.0
            w = controller.follow_dir * MAX_ANGULAR
            return v, w, False

        # --------------------------------------------------------------
        # Normal go‑to‑goal motion
        # --------------------------------------------------------------
        # Angular command – proportional to heading error, saturated.
        w = MAX_ANGULAR * math.tanh(KP_ANGLE * angle_error)

        # Forward speed – full speed when heading is aligned,
        # reduced when we need to turn sharply or when we near the goal.
        speed_factor = max(0.0, math.cos(angle_error))
        approach_factor = min(1.0, distance_to_goal / 2.0)
        v = MAX_SPEED * speed_factor * approach_factor

        return v, w, False

    else:   # controller.mode == "wall_follow"
        # --------------------------------------------------------------
        # If the front is still blocked, keep rotating in place.
        # --------------------------------------------------------------
        if front_min < SAFE_FRONT:
            v = 0.0
            w = controller.follow_dir * MAX_ANGULAR
            return v, w, False

        # --------------------------------------------------------------
        # Wall‑following control
        # --------------------------------------------------------------
        side_dist = left_min if controller.follow_dir == 1 else right_min
        side_error = side_dist - TARGET_SIDE

        # Keep the chosen side at the target distance.
        w_wall = KP_SIDE * side_error * controller.follow_dir

        # Small bias toward the goal direction so we eventually leave the wall.
        w_goal = 0.3 * KP_ANGLE * angle_error

        w_raw = w_wall + w_goal
        w = MAX_ANGULAR * math.tanh(w_raw)

        v = WALL_SPEED

        # --------------------------------------------------------------
        # Exit wall‑following: front clear, goal direction clear, and roughly aligned.
        # --------------------------------------------------------------
        if (front_min > SAFE_FRONT * 1.5 and
                goal_dir_dist > SAFE_FRONT * 1.5 and
                abs(angle_error) < 0.4):
            controller.mode = "go_to_goal"

        return v, w, False

# ========================= [END EDIT REGION] ===============================

```