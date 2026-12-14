**`gpt4_carter_run.py`** – only the `[EDIT REGION]` block has been replaced. All other lines of the original file stay exactly as they were.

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


# ----------------------------------------------------------------------
# Persistent state (stored on the function object)
# ----------------------------------------------------------------------
def _init_state():
    """Initialise attributes the first time the controller is called."""
    controller.last_t = 0.0
    controller.last_goal_dist = None
    controller.stuck_time = 0.0
    controller.spin_time = 0.0
    controller.in_spin = False


def controller(t, pose, env):
    """
    Deterministic potential‑field controller.

    * Attractive force points toward the goal.
    * Repulsive force pushes away from any obstacle that is closer than
      ``SAFE_DIST`` (≈ 1.5 m) in the 180° ray‑fan.
    * If the distance to the goal does not shrink for a few seconds the
      robot spins in place to get out of a possible dead‑lock.
    * The mission ends when the robot is inside the goal disc *and* its yaw
      error is within the allowed tolerance.
    """
    # ------------------------------------------------------------------
    # initialise persistent attributes on first call
    # ------------------------------------------------------------------
    if not hasattr(controller, "last_t"):
        _init_state()

    # ------------------------------------------------------------------
    # unpack current pose
    # ------------------------------------------------------------------
    x, y, yaw = pose
    goal_x, goal_y, goal_yaw = GOAL

    # ------------------------------------------------------------------
    # termination test (goal disc + yaw tolerance)
    # ------------------------------------------------------------------
    dx = goal_x - x
    dy = goal_y - y
    goal_dist = math.hypot(dx, dy)
    yaw_err = _wrap_angle(goal_yaw - yaw)

    if (goal_dist <= MISSION["position_tolerance_m"]
            and abs(yaw_err) <= MISSION["yaw_tolerance_rad"]):
        return 0.0, 0.0, True

    # ------------------------------------------------------------------
    # time delta
    # ------------------------------------------------------------------
    dt = t - controller.last_t if t > controller.last_t else 1.0 / 60.0
    controller.last_t = t

    # ------------------------------------------------------------------
    # progress detection – reset stuck timer when we get noticeably closer
    # ------------------------------------------------------------------
    if controller.last_goal_dist is None:
        controller.last_goal_dist = goal_dist

    if goal_dist < controller.last_goal_dist - 0.02:   # made progress
        controller.stuck_time = 0.0
        controller.in_spin = False
        controller.spin_time = 0.0
    else:
        controller.stuck_time += dt

    controller.last_goal_dist = goal_dist

    # ------------------------------------------------------------------
    # spin‑in‑place mode (triggered after being stuck too long)
    # ------------------------------------------------------------------
    SPIN_TIMEOUT = 3.0          # seconds without progress before we spin
    SPIN_DURATION = 1.5         # seconds of spinning
    SPIN_SPEED = 0.9            # rad/s (positive → turn left)

    if controller.stuck_time > SPIN_TIMEOUT:
        if not controller.in_spin:
            controller.in_spin = True
            controller.spin_time = 0.0

        if controller.spin_time < SPIN_DURATION:
            controller.spin_time += dt
            # spin left, no forward motion
            return 0.0, SPIN_SPEED, False
        else:
            # finished spinning – give the robot a fresh chance
            controller.stuck_time = 0.0
            controller.in_spin = False
            controller.spin_time = 0.0

    # ------------------------------------------------------------------
    # sensor processing – build a repulsive vector from the ray‑fan
    # ------------------------------------------------------------------
    scan = env.raycast_scan()          # [(bearing, distance), ...]
    MAX_RANGE = 6.0
    SAFE_DIST = 1.5                    # start repelling when < 1.5 m ahead
    REP_GAIN = 2.0                     # strength of repulsion
    ATT_GAIN = 1.0                     # strength of attraction

    # attractive vector (world → robot frame)
    # rotate world vector (dx, dy) into robot's local coordinates
    cos_y = math.cos(yaw)
    sin_y = math.sin(yaw)
    att_x =  ATT_GAIN * ( cos_y * dx + sin_y * dy)   # forward component
    att_y =  ATT_GAIN * (-sin_y * dx + cos_y * dy)   # left component

    # repulsive vector (already in robot frame)
    rep_x = 0.0
    rep_y = 0.0

    # also keep the closest distance straight ahead (|bearing| <= 20°)
    FRONT_ANGLE = 0.35               # rad ≈ 20°
    front_min = MAX_RANGE

    for bearing, distance in scan:
        d = distance
        if d >= MAX_RANGE:
            continue

        # front sector for speed reduction
        if abs(bearing) <= FRONT_ANGLE:
            front_min = min(front_min, d)

        if d < SAFE_DIST:
            # linear repulsion that grows the nearer we are
            strength = REP_GAIN * (1.0 / d - 1.0 / SAFE_DIST) ** 2
            # unit vector pointing *away* from the obstacle (opposite bearing)
            ux = -math.cos(bearing)
            uy = -math.sin(bearing)
            rep_x += strength * ux
            rep_y += strength * uy

    # ------------------------------------------------------------------
    # combine attractive and repulsive vectors
    # ------------------------------------------------------------------
    tot_x = att_x + rep_x
    tot_y = att_y + rep_y

    # If the resultant is almost zero (e.g., trapped), just spin a bit
    if math.hypot(tot_x, tot_y) < 0.001:
        return 0.0, SPIN_SPEED, False

    # Desired bearing in robot frame (0 = straight ahead, + = left)
    desired_bearing = math.atan2(tot_y, tot_x)

    # ------------------------------------------------------------------
    # angular command
    # ------------------------------------------------------------------
    KP_ANG = 1.4
    MAX_ANG = 1.2
    w = KP_ANG * desired_bearing
    w = max(-MAX_ANG, min(MAX_ANG, w))

    # ------------------------------------------------------------------
    # forward speed command
    # ------------------------------------------------------------------
    MAX_SPEED = 0.9          # m/s – modest to give avoidance room
    # Reduce speed when we are not pointing toward the resultant direction
    cos_factor = max(0.0, math.cos(desired_bearing))

    # Additional slowdown if something is directly in front
    if front_min < 0.6:
        front_factor = front_min / 0.6          # 0 → 1
    else:
        front_factor = 1.0

    # Slow down as we approach the goal
    goal_factor = min(1.0, goal_dist / 5.0)

    v = MAX_SPEED * cos_factor * front_factor * goal_factor
    v = max(0.0, min(MAX_SPEED, v))

    return v, w, False


# ========================= [END EDIT REGION] ===============================
```