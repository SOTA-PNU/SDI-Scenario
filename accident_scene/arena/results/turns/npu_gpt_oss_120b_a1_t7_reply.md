```python
# [EDIT REGION] mission controller - modify ONLY this block
# ===========================================================================


# -------------------------------------------------------------------------
# Persistent simple state (kept between calls)
# -------------------------------------------------------------------------
_STATE = {
    "mode": "go",        # "go" = head for goal, "wall" = follow obstacle
    "turn_dir": 1,       # 1 = turn left, -1 = turn right (chosen when we hit)
}


def _normalize_angle(a):
    """Wrap angle to the interval [-π, π]."""
    while a > math.pi:
        a -= 2.0 * math.pi
    while a < -math.pi:
        a += 2.0 * math.pi
    return a


def _line_to_goal_clear(scan, rel_goal_heading, cone_half, safe_dist):
    """
    Return True if no ray within ±cone_half of *rel_goal_heading* reports a
    distance smaller than *safe_dist*.
    """
    for bearing, dist in scan:
        if abs(_normalize_angle(bearing - rel_goal_heading)) <= cone_half:
            if dist < safe_dist:
                return False
    return True


def controller(t, pose, env):
    """
    Bug‑2 style “go‑to‑goal + wall‑follow” controller.

    1️⃣  If we are inside the goal disc **and** yaw is within tolerance → stop.
    2️⃣  Otherwise we are either in “go” mode (drive straight to the goal) or
        in “wall” mode (follow the obstacle on the left side).
    3️⃣  In “go” mode we look a short distance ahead (SAFE_DIST).  If something
        is closer we switch to “wall” mode and start turning left.
    4️⃣  In “wall” mode we keep a low forward speed while turning left.
        As soon as the direct line to the goal becomes clear we switch back
        to “go” mode.
    """
    # ------------------------------------------------------------------
    # 1️⃣  Tunable constants
    # ------------------------------------------------------------------
    MAX_V = 1.0                     # m/s (forward speed limit)
    MAX_W = 1.0                     # rad/s (yaw‑rate limit)
    SAFE_DIST = 2.0                 # start avoiding when an obstacle is this close
    FRONT_CONE = math.radians(30)   # half‑width of the forward‑obstacle cone
    GOAL_CLEAR_CONE = math.radians(15)  # cone we require to be clear to resume GO
    MIN_SPEED_GO = 0.2              # minimum forward speed while following wall
    GO_SPEED_FACTOR = 0.8           # factor for speed when heading roughly to goal
    # ------------------------------------------------------------------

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
        # Goal satisfied – stop and signal completion
        return 0.0, 0.0, True

    # ------------------------------------------------------------------
    # 4️⃣  Scan the environment (61 beams, 180° fan)
    # ------------------------------------------------------------------
    scan = env.raycast_scan()   # [(bearing, distance), ...]

    # ------------------------------------------------------------------
    # 5️⃣  Heading to goal expressed relative to robot heading
    # ------------------------------------------------------------------
    world_goal_heading = math.atan2(dy, dx)               # world‑frame angle
    rel_goal_heading = _normalize_angle(world_goal_heading - yaw)

    # ------------------------------------------------------------------
    # 6️⃣  State machine
    # ------------------------------------------------------------------
    mode = _STATE["mode"]

    # --------------------------------------------------------------
    # GO mode – try to drive straight to the goal
    # --------------------------------------------------------------
    if mode == "go":
        # Look for any obstacle in the forward cone that is closer than SAFE_DIST
        obstacle_ahead = None
        for bearing, dist in scan:
            if abs(_normalize_angle(bearing)) <= FRONT_CONE and dist < SAFE_DIST:
                if obstacle_ahead is None or dist < obstacle_ahead[1]:
                    obstacle_ahead = (bearing, dist)

        if obstacle_ahead:
            # Obstacle too close → switch to wall‑follow mode, turn left
            _STATE["mode"] = "wall"
            _STATE["turn_dir"] = 1.0          # left turn
            mode = "wall"                     # handle wall mode in this step

    # --------------------------------------------------------------
    # WALL mode – follow the obstacle on the left side
    # --------------------------------------------------------------
    if mode == "wall":
        # Turn left at max rate while moving slowly
        w = _STATE["turn_dir"] * MAX_W
        v = MAX_V * MIN_SPEED_GO

        # Check whether the direct line to the goal is now clear.
        # If no obstacle within SAFE_DIST in a narrow cone around the goal direction,
        # we can go back to GO mode.
        if _line_to_goal_clear(scan, rel_goal_heading, GOAL_CLEAR_CONE, SAFE_DIST):
            _STATE["mode"] = "go"
            # Re‑compute heading error for this step (now we are leaving wall mode)
            heading_error = rel_goal_heading
            w = max(-MAX_W, min(MAX_W, K_W * heading_error))
            # Speed proportional to how well we are aligned
            speed_factor = 1.0 - min(1.0, abs(heading_error) / math.pi)
            v = MAX_V * max(MIN_SPEED_GO, speed_factor)
        return v, w, False

    # ------------------------------------------------------------------
    # 7️⃣  GO mode – compute normal go‑to‑goal commands (no immediate obstacle)
    # ------------------------------------------------------------------
    # Proportional yaw‑rate toward the goal
    K_W = 1.5
    w = K_W * rel_goal_heading
    w = max(-MAX_W, min(MAX_W, w))

    # Forward speed: slower when we are not pointing toward the goal
    speed_factor = 1.0 - min(1.0, abs(rel_goal_heading) / math.pi)
    # Give a small boost when we are roughly aligned
    speed_factor = max(GO_SPEED_FACTOR * speed_factor, 0.2)
    v = MAX_V * speed_factor
    v = max(0.0, min(MAX_V, v))

    return v, w, False


# ========================= [END EDIT REGION] ===============================
```