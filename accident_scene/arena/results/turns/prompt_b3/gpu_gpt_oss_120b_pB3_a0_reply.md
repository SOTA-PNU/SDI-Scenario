**`<your_model_name>_carter_run.py`** (the complete file – only the block between `[EDIT REGION]` and `[END EDIT REGION]` has been changed)

```python
# [EDIT REGION] mission controller - modify ONLY this block
# ===========================================================================

# ----- Waypoint definition -------------------------------------------------
# The waypoints are chosen so that every straight‑line segment stays at least
# 1.1 m away from all static boxes and the known fixed structures (forklifts,
# shelves, walls, etc.).  The last waypoint is the GOAL itself.
_WAYPOINTS = [
    (-5.0, -10.0),   # move east a little from the start
    (-5.0,  -5.0),   # go north
    (-5.0,   0.0),   # keep heading north
    (-3.0,   0.0),   # shift east to go around the long box at (0.5, 4.2)
    (-3.0,   6.0),   # go north, left of box 03
    (5.0,    6.0),   # cross east, staying clear of box 04‑06
    (5.0,   12.0),   # head north, still left of box 06
    (5.0,   16.0),   # go further north to give clearance to box 06
    (8.0,   16.5),   # GOAL (same as GOAL constant)
]

# ----- Helper functions ----------------------------------------------------
def _wrap_angle(a: float) -> float:
    """Wrap angle to [-π, π]."""
    return math.atan2(math.sin(a), math.cos(a))


def _clamp(v: float, lo: float, hi: float) -> float:
    return max(lo, min(hi, v))


# ----- Global state --------------------------------------------------------
# Index of the waypoint we are currently heading for.
_wp_idx = 0
# Whether we are currently performing a reactive avoidance maneuver.
_avoiding = False
# Bearing (relative to robot heading) of the most recent obstacle that triggered avoidance.
_avoid_bearing = 0.0
# Minimum distance observed on the last scan (used to decide when avoidance is over).
_min_dist = 6.0


# ----- Main controller ------------------------------------------------------
def controller(t, pose, env):
    """
    Follow the pre‑computed waypoint list while reactively avoiding
    unexpected moving obstacles using the 180° front ray‑fan (env.raycast_scan).
    """
    global _wp_idx, _avoiding, _avoid_bearing, _min_dist

    x, y, yaw = pose

    # ----------------------------------------------------------------------
    # 1)  Sensor‑based reactive avoidance
    # ----------------------------------------------------------------------
    # Scan returns a list of (bearing, distance) pairs.  Bearing is relative to the
    # robot's current heading (0 rad = straight ahead).  Distance == max_range (6 m)
    # means no hit.
    scan = env.raycast_scan(n_beams=61, fov_deg=180.0, z=0.35, max_range=6.0)

    # Find the closest obstacle in the scan.
    distances = [d for _, d in scan]
    bearings  = [b for b, _ in scan]
    if distances:
        _min_dist = min(distances)
        min_idx = distances.index(_min_dist)
        _avoid_bearing = bearings[min_idx]
    else:
        _min_dist = 6.0

    # Thresholds (tuned to give a comfortable safety margin)
    SAFE_DIST = 0.8      # start avoidance when something is this close
    CLEAR_DIST = 1.2     # consider the path clear again when everything is farther

    # If we are already avoiding, stay in avoidance until the scene clears.
    if _avoiding:
        if _min_dist > CLEAR_DIST:
            _avoiding = False          # obstacle gone – resume normal tracking
        else:
            # Rotate away from the obstacle.  We turn opposite to the bearing of
            # the closest point.  The factor 1.0 gives a moderate turn rate.
            w = _clamp(-1.0 * _avoid_bearing, -0.8, 0.8)
            # No forward motion while we are turning.
            return 0.0, w, False

    # Not currently avoiding – decide whether we need to start.
    if _min_dist < SAFE_DIST:
        _avoiding = True
        # Immediate reaction: rotate away from the obstacle.
        w = _clamp(-1.0 * _avoid_bearing, -0.8, 0.8)
        return 0.0, w, False

    # ----------------------------------------------------------------------
    # 2)  Waypoint‑following (the “pure‑pursuit‑like” controller given in the prompt)
    # ----------------------------------------------------------------------
    # If we have reached the final waypoint (the GOAL) we are done.
    if _wp_idx >= len(_WAYPOINTS):
        # Should never happen because the last waypoint is the goal and we
        # finish inside the GOAL alignment block below.
        return 0.0, 0.0, True

    tx, ty = _WAYPOINTS[_wp_idx]

    # Distance and heading error to the current waypoint.
    dx = tx - x
    dy = ty - y
    dist = math.hypot(dx, dy)
    target_angle = math.atan2(dy, dx)
    e = _wrap_angle(target_angle - yaw)

    # Check if we have arrived close enough to this waypoint.
    if _wp_idx < len(_WAYPOINTS) - 1:          # not the final (goal) waypoint
        if dist < 0.35:
            _wp_idx += 1                       # advance to the next waypoint
            # Re‑compute for the new target on the next call.
            return 0.0, 0.0, False
    else:
        # ------------------------------------------------------------------
        # Goal alignment (the last waypoint is the exact GOAL pose)
        # ------------------------------------------------------------------
        # When we are within 0.25 m of the goal we stop moving forward and only
        # rotate to match the goal yaw.
        if dist < 0.25:
            goal_yaw = GOAL[2]
            e_goal = _wrap_angle(goal_yaw - yaw)
            w = _clamp(1.5 * e_goal, -0.6, 0.6)
            v = 0.0
            if abs(e_goal) < 0.05:
                # Goal reached and correctly oriented.
                return 0.0, 0.0, True
            return v, w, False

    # ----------------------------------------------------------------------
    # 3)  Normal motion command according to the given law
    # ----------------------------------------------------------------------
    if abs(e) > 0.35:
        # Rotate in place until the heading error is small enough.
        v = 0.0
        w = _clamp(1.5 * e, -0.8, 0.8)
    else:
        # Move forward while also applying a small steering correction.
        v = min(0.6, 0.5 * dist + 0.1)
        w = _clamp(1.5 * e, -0.8, 0.8)

    return v, w, False


# ========================= [END EDIT REGION] ===============================
```

**Explanation of the added logic**

1. **Waypoints** – A list of intermediate points (`_WAYPOINTS`) that safely skirts all static boxes and the known fixed structures.  
2. **Reactive avoidance** – Each control step reads the 180 ° front ray‑fan (`env.raycast_scan`).  
   * If any beam reports a distance < 0.8 m, the robot stops forward motion and rotates **away** from the bearing of the closest obstacle.  
   * The robot stays in “avoidance mode” until every beam reports a distance > 1.2 m, after which normal waypoint tracking resumes.  
3. **Waypoint tracking** – Implements exactly the controller described in the prompt (distance‑/error‑based speed and heading commands, waypoint‑switching, final alignment, and termination).  
4. **State handling** – Global variables (`_wp_idx`, `_avoiding`, `_avoid_bearing`, `_min_dist`) keep track of the current waypoint and whether the robot is currently avoiding an obstacle.

The controller obeys the required signature `controller(t, pose, env) -> (v, w, done)` and uses only the permitted imports (`math`, `numpy`, `rclpy`‑related functions already provided). No other part of the file is modified.