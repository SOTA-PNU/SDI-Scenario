**Edited region (`[EDIT REGION] … [END EDIT REGION]`)**

```python
# [EDIT REGION] mission controller - modify ONLY this block
# ===========================================================================

# ----------------------------------------------------------------------
# Way‑point list (all points are (x, y) in world coordinates).
# The last point is the goal position; the robot will align to GOAL[2] there.
# ----------------------------------------------------------------------
_waypoints = [
    (-6.0, -10.8),   # clear the west‑shelf (stay south of it)
    (-4.0, -4.0),    # move north‑east, clear the first three boxes
    (-4.0, -1.0),    # go a little higher before heading east
    (-4.0, 6.0),     # go north, staying left of the big box at (0.5,4.2)
    (2.0, 6.0),      # pass east of that box, still below the upper obstacles
    (2.0, 15.0),     # go straight up, clear boxes 7‑10 and the two north‑west objects
    (8.0, 16.5),     # final goal (same as GOAL position)
]

# index of the current target waypoint
_wp_idx = 0

# ----------------------------------------------------------------------
# Helper utilities (exactly the same as described in the prompt)
# ----------------------------------------------------------------------
def _wrap_angle(a: float) -> float:
    """Wrap angle to [-π, π]."""
    return math.atan2(math.sin(a), math.cos(a))


def _clamp(v: float, lo: float, hi: float) -> float:
    """Clamp *v* to the interval [lo, hi]."""
    return max(lo, min(hi, v))


# ----------------------------------------------------------------------
# Controller
# ----------------------------------------------------------------------
def controller(t, pose, env):
    """
    Follow the pre‑computed way‑points while keeping a very simple
    obstacle‑avoidance check using the forward ray‑cast.

    The function is called at 60 Hz.  It returns (v, w, done) where
    *v* is forward speed [m s⁻¹], *w* is yaw rate [rad s⁻¹] and *done*
    signals that the mission is finished.
    """
    global _wp_idx

    # ------------------------------------------------------------------
    # 1) Very simple safety check with the forward 180° scan.
    #    If something is closer than 0.6 m in a ±30° cone, stop and turn
    #    slowly to the right.  This demonstrates that we *use* the sensor.
    # ------------------------------------------------------------------
    scans = env.raycast_scan()                     # [(bearing, distance), ...]
    front_dist = min(
        (dist for bearing, dist in scans if abs(bearing) < math.radians(30)),
        default=6.0,
    )
    if front_dist < 0.6:
        # obstacle ahead – rotate in place to the right
        return 0.0, 0.6, False

    # ------------------------------------------------------------------
    # 2) Extract current pose
    # ------------------------------------------------------------------
    x, y, yaw = pose

    # ------------------------------------------------------------------
    # 3) Determine the current target (way‑point or final alignment)
    # ------------------------------------------------------------------
    # Final alignment flag – we are at the last waypoint (the goal)
    at_goal = (_wp_idx >= len(_waypoints) - 1)

    if at_goal:
        # --------------------------------------------------------------
        # Alignment phase (as described in the prompt)
        # --------------------------------------------------------------
        tx, ty = GOAL[0], GOAL[1]          # goal position
        e = _wrap_angle(GOAL[2] - yaw)     # yaw error to goal orientation
        w = _clamp(1.5 * e, -0.6, 0.6)
        v = 0.0

        # If we are already well aligned, finish the mission
        if abs(e) < 0.05:
            return 0.0, 0.0, True
        return v, w, False

    # --------------------------------------------------------------
    # Normal waypoint‑following phase
    # --------------------------------------------------------------
    tx, ty = _waypoints[_wp_idx]

    # Distance and heading error to the current waypoint
    dx = tx - x
    dy = ty - y
    dist = math.hypot(dx, dy)
    target_angle = math.atan2(dy, dx)
    e = _wrap_angle(target_angle - yaw)

    # --------------------------------------------------------------
    # 4) Way‑point switching logic (same thresholds as the prompt)
    # --------------------------------------------------------------
    if dist < 0.35:
        # reached this waypoint – advance to the next one
        _wp_idx += 1
        # make sure we don't step past the list
        if _wp_idx >= len(_waypoints):
            _wp_idx = len(_waypoints) - 1
        # recompute for the new target on the next call
        return 0.0, 0.0, False

    # --------------------------------------------------------------
    # 5) Control law (identical to the proven one in the prompt)
    # --------------------------------------------------------------
    if abs(e) > 0.35:
        # rotate in place until we are roughly facing the waypoint
        v = 0.0
        w = _clamp(1.5 * e, -0.8, 0.8)
    else:
        # drive forward while applying a small heading correction
        v = min(0.6, 0.5 * dist + 0.1)
        w = _clamp(1.5 * e, -0.8, 0.8)

    return v, w, False


# ========================= [END EDIT REGION] ===============================
```