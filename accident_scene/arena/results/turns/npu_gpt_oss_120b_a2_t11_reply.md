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
    Deterministic waypoint‑following controller with a simple front‑obstacle
    avoidance fallback.

    1. The robot follows a hard‑coded list of waypoints that steer it around
       the known box cluster in the centre of the arena.
    2. When the robot is within ``WP_TOL`` of the current waypoint it switches
       to the next one.  The final waypoint is the actual GOAL.
    3. A very short safety rule stops forward motion and turns right whenever
       any ray reports a distance smaller than ``SAFE_DIST``.
    4. Success is reported when the robot reaches the final GOAL within the
       position‑ and yaw‑tolerances defined in ``MISSION``.
    """
    # ----------------------------------------------------------------------
    # Tunable deterministic parameters
    # ----------------------------------------------------------------------
    MAX_SPEED   = 0.8    # m/s – nominal forward speed
    MAX_TURN    = 1.0    # rad/s – max yaw rate
    SAFE_DIST   = 0.6    # m – distance that triggers emergency stop‑and‑turn
    WP_TOL      = 0.5    # m – waypoint acceptance radius
    KP_HEADING  = 2.5    # proportional gain on heading error
    # ----------------------------------------------------------------------

    # ----------------------------------------------------------------------
    # Persistent state (attached to the function object)
    # ----------------------------------------------------------------------
    if not hasattr(controller, "waypoints"):
        # Waypoints are chosen to stay clear of the central box cluster.
        # They are expressed in world coordinates (x, y).
        controller.waypoints = [
            (-9.0, -5.0),   # move north along the western wall
            (-9.0,  8.0),   # continue north past the boxes
            ( 0.0,  8.0),   # cut east across the clear corridor
            ( 8.0, 16.5),   # final goal (same yaw as GOAL)
        ]
        controller.wp_idx = 0  # index of the current target waypoint
    wp_idx = controller.wp_idx
    waypoints = controller.waypoints

    # ----------------------------------------------------------------------
    # Unpack current pose and goal (for the final success test)
    # ----------------------------------------------------------------------
    x, y, yaw = pose
    goal_x, goal_y, goal_yaw = GOAL

    # ----------------------------------------------------------------------
    # Success test (only when we are aiming at the final waypoint)
    # ----------------------------------------------------------------------
    if wp_idx == len(waypoints) - 1:
        dx = goal_x - x
        dy = goal_y - y
        dist_to_goal = math.hypot(dx, dy)
        if (dist_to_goal <= MISSION["position_tolerance_m"] and
                abs(_wrap_angle(goal_yaw - yaw)) <= MISSION["yaw_tolerance_rad"]):
            # Reset for a clean next run (not strictly required)
            controller.wp_idx = 0
            return 0.0, 0.0, True

    # ----------------------------------------------------------------------
    # Determine the current target waypoint
    # ----------------------------------------------------------------------
    target_x, target_y = waypoints[wp_idx]

    # ----------------------------------------------------------------------
    # Check if we have arrived at the current waypoint
    # ----------------------------------------------------------------------
    if math.hypot(target_x - x, target_y - y) <= WP_TOL:
        # Advance to the next waypoint (if any)
        if wp_idx < len(waypoints) - 1:
            controller.wp_idx = wp_idx + 1
            wp_idx = controller.wp_idx
            target_x, target_y = waypoints[wp_idx]

    # ----------------------------------------------------------------------
    # Compute heading error toward the current waypoint
    # ----------------------------------------------------------------------
    bearing_world = math.atan2(target_y - y, target_x - x)   # absolute bearing
    heading_error = _wrap_angle(bearing_world - yaw)        # relative to robot heading

    # ----------------------------------------------------------------------
    # Front‑obstacle safety check (emergency stop‑and‑turn right)
    # ----------------------------------------------------------------------
    scans = env.raycast_scan()          # [(bearing, distance), ...] 61 beams
    front_min = min(
        (dist for bearing, dist in scans if abs(bearing) <= math.radians(30)),
        default=6.0,
    )
    if front_min < SAFE_DIST:
        # Turn right (negative yaw rate) while staying in place
        v = 0.0
        w = -MAX_TURN
        return v, w, False

    # ----------------------------------------------------------------------
    # Normal go‑to‑waypoint control
    # ----------------------------------------------------------------------
    # Proportional yaw rate, clamped
    w = max(-MAX_TURN, min(MAX_TURN, KP_HEADING * heading_error))

    # Reduce speed when a large turn is required
    speed_factor = max(0.0, 1.0 - abs(heading_error) / (math.pi / 2))
    v = MAX_SPEED * speed_factor

    # When we are already well aligned, go full speed
    if abs(heading_error) < math.radians(10):
        v = MAX_SPEED

    # Never command reverse motion
    v = max(0.0, v)

    return v, w, False


# ========================= [END EDIT REGION] ===============================
```