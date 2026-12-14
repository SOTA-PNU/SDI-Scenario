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
    Bug‑algorithm style controller.

    1. **Go‑to‑goal** – proportional heading control while the front is clear.
    2. **Wall‑following** – when an obstacle is detected inside SAFE_DIST in the
       forward ±30° cone, switch to “wall” mode and turn right (negative yaw‑rate)
       while moving slowly.  The robot stays in this mode until the forward cone
       becomes clear *and* the bearing to the goal is roughly aligned (±20°).
    3. Success – robot is inside the position‑ and yaw‑tolerances from MISSION.
    """
    # ----------------------------------------------------------------------
    # Tunable parameters (deterministic, no randomness)
    # ----------------------------------------------------------------------
    MAX_SPEED = 0.8               # m/s – modest speed to keep a safety margin
    MAX_TURN = 0.8                # rad/s – max yaw rate
    SAFE_DIST = 1.2               # m – start avoidance when something this close ahead
    GOAL_ANGLE_TOL = math.radians(20)   # rad – when we consider the goal direction “clear”
    KP_HEADING = 2.0              # proportional gain for go‑to‑goal heading
    # ----------------------------------------------------------------------

    # -------------------------------------------------------
    # Persistent simple state machine (attached to the function)
    # -------------------------------------------------------
    if not hasattr(controller, "mode"):
        # mode: "go" (default) or "wall"
        controller.mode = "go"
    mode = controller.mode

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
        # reset mode for a clean next run (not required but tidy)
        controller.mode = "go"
        return 0.0, 0.0, True

    # -------------------------------------------------------
    # Helper: minimum distance of rays whose bearing lies in [b_min, b_max]
    # -------------------------------------------------------
    scans = env.raycast_scan()          # [(bearing, distance), ...] 61 beams

    def _min_dist(b_min, b_max):
        dists = [d for b, d in scans if b_min <= b <= b_max]
        return min(dists) if dists else 6.0   # 6.0 == max_range → no hit

    # -------------------------------------------------------
    # Sensor‑derived quantities
    # -------------------------------------------------------
    front_min = _min_dist(-math.radians(30), math.radians(30))

    # Bearing to goal expressed relative to the robot's current heading
    goal_bearing_world = math.atan2(dy, dx)          # absolute bearing
    goal_bearing_rel = _wrap_angle(goal_bearing_world - yaw)

    # -------------------------------------------------------
    # State machine logic
    # -------------------------------------------------------
    if mode == "go":
        # If something is too close ahead, switch to wall‑following mode
        if front_min < SAFE_DIST:
            controller.mode = "wall"
            mode = "wall"
        else:
            # Normal go‑to‑goal behaviour
            heading_error = goal_bearing_rel
            w = max(-MAX_TURN, min(MAX_TURN, KP_HEADING * heading_error))

            # Reduce speed when a large turn is required
            speed_factor = max(0.0, 1.0 - abs(heading_error) / (math.pi / 2))
            v = MAX_SPEED * speed_factor

            # When already well aligned, go full speed
            if abs(heading_error) < math.radians(10):
                v = MAX_SPEED

            v = max(0.0, v)          # never command reverse
            return v, w, False

    # -------------------------------------------------------
    # Wall‑following mode (right‑hand rule)
    # -------------------------------------------------------
    # Turn right while crawling forward slowly
    w = -MAX_TURN
    v = 0.25

    # Condition to leave wall mode:
    #  * front cone is clear again, and
    #  * the goal direction lies within a modest cone (±GOAL_ANGLE_TOL)
    #    so that we can safely resume goal‑directed travel.
    if front_min >= SAFE_DIST and abs(goal_bearing_rel) <= GOAL_ANGLE_TOL:
        controller.mode = "go"

    return v, w, False


# ========================= [END EDIT REGION] ===============================
```