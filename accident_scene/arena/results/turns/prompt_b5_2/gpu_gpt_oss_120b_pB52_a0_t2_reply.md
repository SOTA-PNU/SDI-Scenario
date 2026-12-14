```python
# [EDIT REGION] mission controller - modify ONLY this block
# ===========================================================================

# ----------------------------------------------------------------------
# 1) Way‑point list (including the final GOAL).  The robot will follow them
#    in order using the “pure‑pursuit‑style” controller that was proven to
#    work in the earlier experiments.
# ----------------------------------------------------------------------
_WAYPOINTS = [
    # (x, y) – yaw is not used while travelling, only at the very end.
    (-5.0, -10.8),   # move east a little to clear the left wall / shelf
    (-5.0, -4.0),    # go north, staying clear of the left‑hand forklift
    (0.0, -4.0),     # head east, pass under the central forklift
    (0.0, 2.0),      # go north, between the two small boxes at x≈‑2
    (2.5, 2.0),      # move east, get to the right side of the central corridor
    (2.5, 5.0),      # north – clear boxes 03‑05
    (5.0, 5.0),      # east – stay right of the long box 03
    (5.0, 14.0),     # north – clear all middle‑row boxes and the north‑west fixed object
    (8.0, 14.0),     # east – line up with the goal column
    (8.0, 16.5),     # GOAL (final position)
]

# ----------------------------------------------------------------------
# 2) Helper utilities
# ----------------------------------------------------------------------
def _wrap(a):
    """Wrap angle to [-π, π]."""
    return math.atan2(math.sin(a), math.cos(a))


def _clamp(v, lo, hi):
    return max(lo, min(v, hi))


# ----------------------------------------------------------------------
# 3) Global controller state (persisted between calls)
# ----------------------------------------------------------------------
_state = {
    "wp_idx": 0,          # current waypoint index
    "avoiding": False,    # are we currently in an avoidance manoeuvre?
    "align_done": False,  # have we entered the final alignment stage?
}


# ----------------------------------------------------------------------
# 4) The controller itself
# ----------------------------------------------------------------------
def controller(t, pose, env):
    """
    Follow the predefined way‑points while using the front (and back) 2‑D
    lidar to steer around unexpected obstacles.
    """
    # ------------------------------------------------------------------
    # 4.1) Shortcut – if we have already reported success, keep returning done.
    # ------------------------------------------------------------------
    if _state["align_done"]:
        # stay still – the harness will stop the robot after we return True.
        return 0.0, 0.0, True

    # ------------------------------------------------------------------
    # 4.2) Sensor reading – combine front and back 2‑D lidar points.
    # ------------------------------------------------------------------
    front_pts = lidar2d_points("front")   # shape (N,2) in robot frame
    back_pts = lidar2d_points("back")
    pts = np.concatenate((front_pts, back_pts), axis=0) if front_pts.size and back_pts.size else (
        front_pts if front_pts.size else back_pts
    )

    # ------------------------------------------------------------------
    # 4.3) Simple reactive avoidance.
    #      If any point in the forward half‑plane (x > 0) is closer than
    #      SAFE_DIST, we turn left until the way is clear again.
    # ------------------------------------------------------------------
    SAFE_DIST = 0.8   # meters – a bit less than the 1.1 m margin used in the
                      # reference runs, to give us reaction time.
    if pts.size:
        # points with x > 0 are in front of the robot
        front_half = pts[pts[:, 0] > 0.0]
        if front_half.size:
            dists = np.linalg.norm(front_half, axis=1)
            min_dist = dists.min()
        else:
            min_dist = float("inf")
    else:
        min_dist = float("inf")

    if _state["avoiding"]:
        # We are already turning left – keep doing it until the path clears.
        if min_dist > SAFE_DIST + 0.2:          # add a small hysteresis
            _state["avoiding"] = False           # path is clear, resume normal tracking
        else:
            # keep rotating left, no forward motion
            return 0.0, 0.5, False                # modest left turn rate
    else:
        if min_dist < SAFE_DIST:
            # obstacle too close – start avoidance turn
            _state["avoiding"] = True
            return 0.0, 0.5, False                # left turn, no forward speed

    # ------------------------------------------------------------------
    # 4.4) Way‑point tracking (the proven controller from the prompt)
    # ------------------------------------------------------------------
    idx = _state["wp_idx"]
    # If we have already reached the last waypoint (the GOAL), enter alignment.
    if idx >= len(_WAYPOINTS):
        # Should never happen because we stop at the previous step,
        # but guard against index errors.
        return 0.0, 0.0, True

    tx, ty = _WAYPOINTS[idx]          # target position
    x, y, yaw = pose
    dx = tx - x
    dy = ty - y
    dist = math.hypot(dx, dy)
    target_angle = math.atan2(dy, dx)
    e = _wrap(target_angle - yaw)      # heading error

    # ------------------------------------------------------------------
    # 4.5) Transition to next waypoint (except for the final GOAL)
    # ------------------------------------------------------------------
    if idx < len(_WAYPOINTS) - 1 and dist < 0.35:
        _state["wp_idx"] = idx + 1
        # fall through to compute the command for the new waypoint
        return controller(t, pose, env)

    # ------------------------------------------------------------------
    # 4.6) Final alignment when we are at the GOAL position.
    # ------------------------------------------------------------------
    if idx == len(_WAYPOINTS) - 1:
        # We are at the last waypoint (the exact goal pose).  Align yaw.
        yaw_err = _wrap(GOAL[2] - yaw)
        if abs(yaw_err) < 0.05:
            # alignment finished – report success
            _state["align_done"] = True
            return 0.0, 0.0, True
        else:
            w = _clamp(1.5 * yaw_err, -0.6, 0.6)
            return 0.0, w, False

    # ------------------------------------------------------------------
    # 4.7) Normal pursuit behaviour (same gains as the reference run)
    # ------------------------------------------------------------------
    if abs(e) > 0.35:
        # rotate in place
        v = 0.0
        w = _clamp(1.5 * e, -0.8, 0.8)
    else:
        v = min(0.6, 0.5 * dist + 0.1)
        w = _clamp(1.5 * e, -0.8, 0.8)

    return v, w, False


# ========================= [END EDIT REGION] ===============================
```