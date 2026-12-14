```python
# [EDIT REGION] mission controller - modify ONLY this block
# ===========================================================================


def _wrap_angle(a):
    """Wrap angle to the interval [-π, π]."""
    while a > math.pi:
        a -= 2 * math.pi
    while a < -math.pi:
        a += 2 * math.pi
    return a


def controller(t, pose, env):
    """
    Bug‑style controller with a tiny state machine.

    1. **Go‑to‑goal** – proportional heading control.
    2. **Avoid** – when something is closer than SAFE_DIST in the front
       ±30° cone, pick the side (left/right) that offers the larger clearance
       and rotate in place (slow forward motion) until the front is clear again.
    3. Success – robot is inside the position‑ and yaw‑tolerances from MISSION.

    No external imports are used; the only persistent data is stored on the
    function object itself (``controller.state``).
    """
    # ----------------------------------------------------------------------
    # Tunable parameters (kept modest to stay inside the 120 s timeout)
    # ----------------------------------------------------------------------
    MAX_SPEED = 1.2               # m/s
    MAX_TURN = 1.0                # rad/s
    SAFE_DIST = 0.9               # m – start avoidance when something this close ahead
    KP_HEADING = 2.0              # proportional gain on heading error
    # ----------------------------------------------------------------------

    # -------------------------------------------------------
    # Initialise persistent state on first call
    # -------------------------------------------------------
    if not hasattr(controller, "state"):
        # mode: "go" or "avoid"
        # turn_dir: +1 → turn left, -1 → turn right (used only in avoid mode)
        controller.state = {"mode": "go", "turn_dir": 0}

    state = controller.state

    # -------------------------------------------------------
    # Unpack pose and goal
    # -------------------------------------------------------
    x, y, yaw = pose
    goal_x, goal_y, goal_yaw = GOAL

    # -------------------------------------------------------
    # Success test
    # -------------------------------------------------------
    dx = goal_x - x
    dy = goal_y - y
    dist_to_goal = math.hypot(dx, dy)
    if (dist_to_goal <= MISSION["position_tolerance_m"] and
            abs(_wrap_angle(goal_yaw - yaw)) <= MISSION["yaw_tolerance_rad"]):
        # reset state for a clean next run (not strictly needed)
        controller.state = {"mode": "go", "turn_dir": 0}
        return 0.0, 0.0, True

    # -------------------------------------------------------
    # Ray‑cast processing – we only need a few aggregated values
    # -------------------------------------------------------
    scans = env.raycast_scan()          # [(bearing, distance), ...] 61 beams

    def _min_dist(b_min, b_max):
        """Minimum distance of rays whose bearing lies in [b_min, b_max]."""
        dists = [d for b, d in scans if b_min <= b <= b_max]
        return min(dists) if dists else 6.0   # 6.0 == max_range → no hit

    # Front cone ±30°
    front_min = _min_dist(-math.radians(30), math.radians(30))

    # Side cones for choosing a turn direction
    left_min  = _min_dist(math.radians(30),  math.radians(90))
    right_min = _min_dist(-math.radians(90), -math.radians(30))

    # -------------------------------------------------------
    # State machine
    # -------------------------------------------------------
    if state["mode"] == "go":
        # If something is too close ahead, switch to avoidance
        if front_min < SAFE_DIST:
            # Choose the side with the larger clearance
            state["turn_dir"] = 1 if left_min > right_min else -1
            state["mode"] = "avoid"
        else:
            # Normal go‑to‑goal behaviour
            goal_bearing = math.atan2(dy, dx)                # absolute bearing
            heading_error = _wrap_angle(goal_bearing - yaw)  # error relative to robot heading

            # Proportional yaw rate
            w = max(-MAX_TURN, min(MAX_TURN, KP_HEADING * heading_error))

            # Speed reduction when a large turn is required
            speed_factor = max(0.0, 1.0 - abs(heading_error) / (math.pi / 2))
            v = MAX_SPEED * speed_factor

            # When we are roughly aligned, go full speed
            if abs(heading_error) < math.radians(10):
                v = MAX_SPEED

            v = max(0.0, v)          # never command reverse
            return v, w, False

    # -------------------------------------------------------
    # Avoidance mode
    # -------------------------------------------------------
    # Keep turning in the previously chosen direction while the front is blocked.
    # Exit avoidance once the front is clear *and* the side we are turning toward
    # also shows enough clearance (to avoid getting stuck hugging a wall).
    turn_dir = state["turn_dir"]
    w = turn_dir * MAX_TURN
    v = 0.12                     # crawl forward while turning

    # Conditions to leave avoidance mode
    front_clear = front_min >= SAFE_DIST
    side_clear = (left_min >= SAFE_DIST) if turn_dir == 1 else (right_min >= SAFE_DIST)

    if front_clear and side_clear:
        state["mode"] = "go"
        state["turn_dir"] = 0

    return v, w, False


# ========================= [END EDIT REGION] ===============================
```