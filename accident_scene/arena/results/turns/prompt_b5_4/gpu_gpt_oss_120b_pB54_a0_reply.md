```python
# [EDIT REGION] mission controller - modify ONLY this block
# ===========================================================================

# ----------------------------------------------------------------------
# Waypoint list (x, y). The last waypoint is the GOAL position.
# These points were chosen to stay at least ~1 m away from all static
# obstacles (boxes, pillars, walls, etc.) as verified with
# `segment_clearance()`.
# ----------------------------------------------------------------------
_WAYPOINTS = [
    (-8.5, -7.0),   # north‑west of box 00
    (-5.0, -3.0),   # between boxes 01 / 02
    (0.0, 2.0),     # central corridor
    (3.0, 6.0),     # north of box 03‑05
    (5.0, 11.0),    # east of the middle‑row boxes
    (6.5, 14.0),    # north‑east of box 06
    (GOAL[0], GOAL[1]),  # final goal position
]

# ----------------------------------------------------------------------
# Simple state holder – persists between controller() calls.
# ----------------------------------------------------------------------
_state = {
    "wp_idx": 0,          # index of the current waypoint in _WAYPOINTS
    "avoid": False,       # are we currently avoiding a dynamic obstacle?
    "avoid_dir": 0.0,     # preferred turn direction while avoiding (rad/s)
}

# ----------------------------------------------------------------------
# Helper math utilities (same as in the reference implementation)
# ----------------------------------------------------------------------
def _wrap(a):
    """Wrap angle to [-π, π]."""
    return math.atan2(math.sin(a), math.cos(a))


def _clamp(v, lo, hi):
    return max(lo, min(v, hi))


# ----------------------------------------------------------------------
# Main controller
# ----------------------------------------------------------------------
def controller(t, pose, env):
    """
    Follow the predefined waypoint list while reacting to unmapped (moving)
    obstacles detected by the on‑board sensors.

    The controller uses the same pure‑pursuit law that was verified to work
    for static waypoints, but adds a very lightweight reactive avoidance:
      * All 2‑D lidar points are gathered, transformed to world coordinates,
        and filtered with `unmapped_points()` so that only points belonging
        to *unknown* (i.e. moving) objects remain.
      * If any such point is closer than `SAFE_DIST` in front of the robot,
        the robot stops forward motion and rotates away from the closest
        point until the danger disappears.
    """
    # ------------------------------------------------------------------
    # Parameters
    # ------------------------------------------------------------------
    SAFE_DIST = 0.8          # [m] distance at which we start avoiding
    FRONT_ANGLE = math.radians(90)   # +/- 90° in front of the robot
    MAX_TURN = 0.8          # [rad/s] limit for avoidance turning
    WAYPOINT_TOL = 0.35      # distance tolerance for waypoint switching
    ALIGN_TOL = 0.05         # yaw tolerance for final alignment

    # ------------------------------------------------------------------
    # 1) Sensor reading – combine front and back 2‑D lidar scans
    # ------------------------------------------------------------------
    pts_front = lidar2d_points("front")   # (N,2) in robot frame
    pts_back = lidar2d_points("back")
    pts_robot = np.vstack([pts_front, pts_back]) if pts_front.size else pts_back

    # Transform to world coordinates
    if pts_robot.size:
        pts_world = to_world(pts_robot, pose)
        # Keep only points that are *not* part of the static map
        unmapped = unmapped_points(pts_world, margin=0.2)
    else:
        unmapped = np.zeros((0, 3))

    # ------------------------------------------------------------------
    # 2) Detect a nearby unmapped obstacle in the forward sector
    # ------------------------------------------------------------------
    avoid_now = False
    avoid_dir = 0.0

    if unmapped.shape[0]:
        # Convert world points back to robot‑local coordinates for easy angle test
        dx = unmapped[:, 0] - pose[0]
        dy = unmapped[:, 1] - pose[1]
        c, s = math.cos(-pose[2]), math.sin(-pose[2])   # rotate by -yaw
        local_x = c * dx - s * dy
        local_y = s * dx + c * dy
        # polar coordinates in robot frame
        r = np.hypot(local_x, local_y)
        theta = np.arctan2(local_y, local_x)          # 0 = forward, + left

        # Points that are in front half‑plane and within SAFE_DIST
        mask = (np.abs(theta) <= FRONT_ANGLE) & (r < SAFE_DIST)
        if np.any(mask):
            avoid_now = True
            # Choose turn direction opposite to the average angle of the danger points
            danger_angles = theta[mask]
            mean_angle = np.mean(danger_angles)
            avoid_dir = -_clamp(1.5 * mean_angle, -MAX_TURN, MAX_TURN)

    # ------------------------------------------------------------------
    # 3) State handling – remember we are in avoidance mode until cleared
    # ------------------------------------------------------------------
    if _state["avoid"]:
        # stay in avoidance mode until no close unmapped points remain
        if not avoid_now:
            _state["avoid"] = False
    else:
        if avoid_now:
            _state["avoid"] = True
            _state["avoid_dir"] = avoid_dir

    # ------------------------------------------------------------------
    # 4) If avoiding, rotate in place; otherwise follow waypoints
    # ------------------------------------------------------------------
    if _state["avoid"]:
        # stop forward motion, rotate away from the obstacle
        v = 0.0
        w = _state["avoid_dir"]
        return v, w, False

    # ------------------------------------------------------------------
    # 5) Pure‑pursuit waypoint tracking (the verified method)
    # ------------------------------------------------------------------
    wp_idx = _state["wp_idx"]
    tx, ty = _WAYPOINTS[wp_idx]

    # distance and heading error to the current waypoint
    dx = tx - pose[0]
    dy = ty - pose[1]
    dist = math.hypot(dx, dy)
    target_yaw = math.atan2(dy, dx)
    e = _wrap(target_yaw - pose[2])

    # Switch to next waypoint if we are close enough (except for the final goal)
    if wp_idx < len(_WAYPOINTS) - 1 and dist < WAYPOINT_TOL:
        _state["wp_idx"] = wp_idx + 1
        tx, ty = _WAYPOINTS[_state["wp_idx"]]
        dx = tx - pose[0]
        dy = ty - pose[1]
        dist = math.hypot(dx, dy)
        target_yaw = math.atan2(dy, dx)
        e = _wrap(target_yaw - pose[2])

    # ------------------------------------------------------------------
    # 6) Final goal handling (alignment & termination)
    # ------------------------------------------------------------------
    if wp_idx == len(_WAYPOINTS) - 1:
        # We are heading for the final GOAL position
        if dist < 0.25:
            # Align to the required final yaw
            e_align = _wrap(GOAL[2] - pose[2])
            w_align = _clamp(1.5 * e_align, -0.6, 0.6)
            v = 0.0
            if abs(e_align) < ALIGN_TOL:
                # Goal reached and aligned – finish the mission
                return 0.0, 0.0, True
            return v, w_align, False

    # ------------------------------------------------------------------
    # 7) Normal waypoint pursuit law (same as the reference)
    # ------------------------------------------------------------------
    if abs(e) > 0.35:
        # turn in place
        v = 0.0
        w = _clamp(1.5 * e, -0.8, 0.8)
    else:
        v = min(0.6, 0.5 * dist + 0.1)
        w = _clamp(1.5 * e, -0.8, 0.8)

    # ------------------------------------------------------------------
    # 8) Debug output (visible in `controller_output` of the harness)
    # ------------------------------------------------------------------
    print(
        "DBG",
        {
            "t": round(t, 2),
            "wp_idx": _state["wp_idx"],
            "pose": tuple(round(v, 3) for v in pose),
            "target": (tx, ty),
            "dist": round(dist, 3),
            "e": round(e, 3),
            "v": round(v, 3),
            "w": round(w, 3),
            "avoid": _state["avoid"],
            "avoid_dir": round(_state.get("avoid_dir", 0.0), 3),
            "unmapped_cnt": int(unmapped.shape[0]),
        },
    )

    return v, w, False


# ========================= [END EDIT REGION] ===============================
```