```python
# [EDIT REGION] mission controller - modify ONLY this block
# ===========================================================================

# ----------------------------------------------------------------------
# Tuning constants (purely heuristic – do not import anything else)
# ----------------------------------------------------------------------
_MAX_SPEED = 1.0          # m/s – top forward speed
_MAX_ANG_SPEED = 0.8      # rad/s – top yaw rate
_KP_ANG = 1.5             # proportional gain for yaw error
_POS_TOL_WP = 0.5         # meters – when we consider a waypoint reached
_SAFE_DIST = 1.0          # meters – start obstacle‑avoidance turn when closer
_TURN_SPEED = 0.6         # rad/s – turn rate while avoiding an obstacle

# ----------------------------------------------------------------------
# Waypoint list (hard‑coded, safe corridor around the static boxes)
# ----------------------------------------------------------------------
# start is implicitly the robot’s spawn pose; the first element is the
# first target we head for.
_WAYPOINTS = [
    (-4.0, -10.8),   # east of the start, clear of the western wall
    (-0.5, -10.8),   # pass south of the low‑lying boxes near the origin
    (-0.5,  2.0),    # go north, left of the long box at (0.5,4.2)
    (4.0,   2.0),    # east across the lower aisle
    (4.0,   6.0),    # north, staying clear of the middle‑row boxes
    (7.0,   6.0),    # east toward the centre‑right side
    (7.0,  12.0),    # north, still below the tall box at (7.625,13.4)
    (7.0,  14.5),    # north, now above that box
    (8.0,  16.5),    # final goal position
]

# internal mutable state – kept between calls
_wp_idx = 0               # which waypoint we are currently heading for
_done_reported = False    # ensure we only signal `done` once


def _norm_angle(a: float) -> float:
    """Wrap angle to the interval [-π, +π]."""
    while a > math.pi:
        a -= 2.0 * math.pi
    while a < -math.pi:
        a += 2.0 * math.pi
    return a


def controller(t, pose, env):
    """
    Simple waypoint‑following controller with very light obstacle avoidance.

    * Drives to the next waypoint using a proportional heading controller.
    * When a forward obstacle is closer than ``_SAFE_DIST`` it turns away
      while slowing down.
    * When the final waypoint (the goal) is reached, it aligns the robot’s
      yaw to the goal yaw and signals ``done=True``.
    """
    global _wp_idx, _done_reported

    # ------------------------------------------------------------------
    # unpack current robot state and mission constants
    # ------------------------------------------------------------------
    x, y, yaw = pose
    goal_x, goal_y, goal_yaw = GOAL
    pos_tol = MISSION["position_tolerance_m"]
    yaw_tol = MISSION["yaw_tolerance_rad"]

    # ------------------------------------------------------------------
    # If we have already signalled completion, keep returning stop.
    # ------------------------------------------------------------------
    if _done_reported:
        return 0.0, 0.0, True

    # ------------------------------------------------------------------
    # Helper: distance to a point
    # ------------------------------------------------------------------
    def _dist(px, py):
        return math.hypot(px - x, py - y)

    # ------------------------------------------------------------------
    # Check if we are at the final waypoint (the goal) and need only
    # to align yaw.
    # ------------------------------------------------------------------
    if _wp_idx >= len(_WAYPOINTS):
        # We are already at the goal position – just align yaw.
        yaw_error = _norm_angle(goal_yaw - yaw)
        if abs(yaw_error) <= yaw_tol:
            _done_reported = True
            return 0.0, 0.0, True
        # Rotate in place toward the desired yaw.
        w = max(-_MAX_ANG_SPEED,
                min(_MAX_ANG_SPEED, _KP_ANG * yaw_error))
        return 0.0, w, False

    # ------------------------------------------------------------------
    # Current target waypoint
    # ------------------------------------------------------------------
    tgt_x, tgt_y = _WAYPOINTS[_wp_idx]

    # If we are close enough to this waypoint, advance to the next one.
    if _dist(tgt_x, tgt_y) <= _POS_TOL_WP:
        _wp_idx += 1
        # Re‑evaluate after advancing (could be the final waypoint).
        return controller(t, pose, env)

    # ------------------------------------------------------------------
    # Desired heading toward the current waypoint
    # ------------------------------------------------------------------
    desired_yaw = math.atan2(tgt_y - y, tgt_x - x)
    yaw_error = _norm_angle(desired_yaw - yaw)

    # Base angular command (proportional controller)
    w = max(-_MAX_ANG_SPEED,
            min(_MAX_ANG_SPEED, _KP_ANG * yaw_error))

    # Base linear speed – slow down when we need to turn sharply.
    v = _MAX_SPEED * max(0.0, math.cos(yaw_error))

    # ------------------------------------------------------------------
    # Very light obstacle avoidance using the forward ray‑fan.
    # ------------------------------------------------------------------
    scan = env.raycast_scan()          # default: 61 beams, 180°, max 6 m
    # Look at bearings within ±30° of the robot’s forward direction.
    min_dist = None
    min_bearing = 0.0
    for bearing, dist in scan:
        if -math.radians(30) <= bearing <= math.radians(30):
            if min_dist is None or dist < min_dist:
                min_dist = dist
                min_bearing = bearing

    if min_dist is not None and min_dist < _SAFE_DIST:
        # Obstacle too close – turn away from it.
        turn_dir = -1.0 if min_bearing > 0 else 1.0   # >0 ⇒ obstacle left ⇒ turn right
        w = turn_dir * _TURN_SPEED
        v = 0.2 * _MAX_SPEED                         # crawl while turning

    # ------------------------------------------------------------------
    # Return the command for this simulation step.
    # ------------------------------------------------------------------
    return v, w, False


# ========================= [END EDIT REGION] ===============================
```