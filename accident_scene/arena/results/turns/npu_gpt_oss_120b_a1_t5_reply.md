```python
# [EDIT REGION] mission controller - modify ONLY this block
# ===========================================================================


# -------------------------------------------------------------------------
# Global state – persists across controller calls
# -------------------------------------------------------------------------
_STATE = {
    "mode": "go",          # "go" → head for goal, "follow" → obstacle‑following
    "turn_dir": 1,         # 1 = turn left, -1 = turn right (set when we hit an obstacle)
    "last_obstacle": None, # (bearing, distance) of the most recent close hit
}


def _normalize_angle(a):
    """Wrap angle to the interval [-π, π]."""
    while a > math.pi:
        a -= 2.0 * math.pi
    while a < -math.pi:
        a += 2.0 * math.pi
    return a


def _path_clear(scan, rel_heading, cone_half, safe_dist):
    """
    Return True if no ray within ±cone_half of *rel_heading* reports a distance
    smaller than *safe_dist*.
    """
    for bearing, dist in scan:
        if abs(_normalize_angle(bearing - rel_heading)) <= cone_half:
            if dist < safe_dist:
                return False
    return True


def controller(t, pose, env):
    """
    Bug‑2 style controller with a tiny amount of persistent state.

    1.  If we are inside the goal disc *and* yaw is within tolerance → stop.
    2.  Otherwise we are either in “go‑to‑goal” mode or “follow‑obstacle”
        mode.
    3.  In “go” mode we head straight for the goal.  If a close obstacle is
        detected in the forward 30° cone we switch to “follow” mode, turning
        away from the obstacle.
    4.  In “follow” mode we keep turning (with a small forward speed) until the
        direct line to the goal becomes clear again, then we switch back to
        “go” mode.
    """
    # ------------------------------------------------------------------
    # 1️⃣  Tunable constants
    # ------------------------------------------------------------------
    MAX_V = 1.0                     # m/s
    MAX_W = 1.0                     # rad/s
    K_W = 1.5                       # proportional gain for heading error
    SAFE_DIST = 0.9                 # start avoiding when an obstacle is this close
    FRONT_CONE = math.radians(30)   # half‑width of the “front” detection cone
    GOAL_CLEAR_CONE = math.radians(15)  # cone we require to be clear to resume GO
    MIN_SPEED_FACTOR = 0.15        # never let speed drop below this fraction

    # ------------------------------------------------------------------
    # 2️⃣  Current pose and goal
    # ------------------------------------------------------------------
    x, y, yaw = pose
    gx, gy, goal_yaw = GOAL

    # ------------------------------------------------------------------
    # 3️⃣  Goal‑reached test
    # ------------------------------------------------------------------
    dx = gx - x
    dy = gy - y
    dist_to_goal = math.hypot(dx, dy)
    yaw_err_to_goal = _normalize_angle(goal_yaw - yaw)

    if (dist_to_goal <= MISSION["position_tolerance_m"] and
            abs(yaw_err_to_goal) <= MISSION["yaw_tolerance_rad"]):
        return 0.0, 0.0, True   # success

    # ------------------------------------------------------------------
    # 4️⃣  Scan the environment (61 beams, 180° fan)
    # ------------------------------------------------------------------
    scan = env.raycast_scan()   # [(bearing, distance), ...]

    # ------------------------------------------------------------------
    # 5️⃣  Helper: heading (world) to goal expressed relative to robot heading
    # ------------------------------------------------------------------
    desired_world_heading = math.atan2(dy, dx)          # world‑frame angle to goal
    rel_heading_to_goal = _normalize_angle(desired_world_heading - yaw)

    # ------------------------------------------------------------------
    # 6️⃣  State machine
    # ------------------------------------------------------------------
    mode = _STATE["mode"]

    if mode == "go":
        # --------------------------------------------------------------
        # Check for a close obstacle directly ahead (within FRONT_CONE)
        # --------------------------------------------------------------
        obstacle_ahead = None
        for bearing, dist in scan:
            if abs(_normalize_angle(bearing)) <= FRONT_CONE and dist < SAFE_DIST:
                if obstacle_ahead is None or dist < obstacle_ahead[1]:
                    obstacle_ahead = (bearing, dist)

        if obstacle_ahead:
            # Switch to follow mode, turn away from the obstacle
            bearing, _ = obstacle_ahead
            _STATE["mode"] = "follow"
            _STATE["turn_dir"] = -1.0 if bearing > 0 else 1.0   # turn opposite side
            _STATE["last_obstacle"] = obstacle_ahead
            # Fall through to follow‑mode handling for this step
            mode = "follow"

    if mode == "follow":
        # --------------------------------------------------------------
        # Follow the obstacle by turning continuously.
        # We stay in this mode until the direct line to the goal is clear.
        # --------------------------------------------------------------
        turn_dir = _STATE["turn_dir"]
        w = turn_dir * MAX_W
        v = MAX_V * MIN_SPEED_FACTOR   # slow forward motion while turning

        # Test whether the path toward the goal is now clear
        if _path_clear(scan, rel_heading_to_goal, GOAL_CLEAR_CONE, SAFE_DIST):
            # Path cleared – go back to straight‑to‑goal mode
            _STATE["mode"] = "go"
            # Re‑compute heading error for this step (now that we are exiting)
            heading_error = rel_heading_to_goal
            w = max(-MAX_W, min(MAX_W, K_W * heading_error))
            # Speed based on how well we are aligned
            speed_factor = 1.0 - min(1.0, abs(heading_error) / math.pi)
            speed_factor = max(MIN_SPEED_FACTOR, speed_factor)
            v = MAX_V * speed_factor
        return v, w, False

    # ------------------------------------------------------------------
    # 7️⃣  GO mode – head straight for the goal (no immediate obstacle)
    # ------------------------------------------------------------------
    heading_error = rel_heading_to_goal
    w = K_W * heading_error
    w = max(-MAX_W, min(MAX_W, w))

    # Speed is reduced when we are not pointing toward the goal
    speed_factor = 1.0 - min(1.0, abs(heading_error) / math.pi)
    speed_factor = max(MIN_SPEED_FACTOR, speed_factor)
    v = MAX_V * speed_factor

    return v, w, False


# ========================= [END EDIT REGION] ===============================
```