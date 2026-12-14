```python
# [EDIT REGION] mission controller - modify ONLY this block
# ===========================================================================

# ----------------------------------------------------------------------
# Helper utilities (same as in the description)
# ----------------------------------------------------------------------
def _wrap(a: float) -> float:
    """Wrap angle to [-π, π]."""
    return math.atan2(math.sin(a), math.cos(a))


def _clamp(v: float, lo: float, hi: float) -> float:
    return max(lo, min(hi, v))


# ----------------------------------------------------------------------
# Waypoint list (x, y) – the last entry is the GOAL position (ignoring yaw)
# ----------------------------------------------------------------------
_WAYPOINTS = [
    (-3.0, -6.0),   # move a little east, then head north
    (-3.0, 2.0),    # clear the low‑lying forklift area
    (4.0, 2.0),     # go east, stay south of the large box at (0.5,4.2)
    (4.0, 6.0),     # head north, clear the middle‑row boxes
    (0.0, 6.0),     # swing west to give room for the north‑side cluster
    (0.0, 14.0),    # go north, stay clear of the two upper boxes (07‑08‑06)
    (GOAL[0], GOAL[1]),  # final target (goal position, yaw handled later)
]

# ----------------------------------------------------------------------
# Global controller state – persisted between calls
# ----------------------------------------------------------------------
_STATE = {
    "wp_idx": 0,          # index of the waypoint we are currently heading to
    "avoid": False,       # are we currently in an avoidance manoeuvre?
    "avoid_cnt": 0,       # how many consecutive steps we have seen a clear front
}

# ----------------------------------------------------------------------
# Parameters for the simple reactive avoidance
# ----------------------------------------------------------------------
_FRONT_OBSTACLE_DIST = 1.0   # [m] distance at which we consider something “in front”
_CLEAR_STEPS_REQUIRED = 5   # how many clean steps before we exit avoidance


def controller(t, pose, env):
    """
    Follow the predefined way‑points while using the front 2‑D lidar to
    reactively avoid unexpected obstacles.

    Returns (v, w, done) as required by the harness.
    """
    # ------------------------------------------------------------------
    # 1)  Read the front 2‑D lidar (latest scan, robot‑frame points)
    # ------------------------------------------------------------------
    front_pts = lidar2d_points("front")          # (N, 2) in robot frame

    # Compute the minimum distance of any point that lies roughly in front
    # (within ±30° of the robot’s forward axis).  The front lidar is already
    # mounted pointing forward (yaw = π), so we just look at the x‑coordinate.
    # Points with x > 0 are in front of the robot.
    front_dist = None
    if front_pts.size > 0:
        # keep points that are in the forward half‑plane
        fwd = front_pts[front_pts[:, 0] > 0.0]
        if fwd.size > 0:
            # Euclidean distance from robot centre
            dists = np.linalg.norm(fwd, axis=1)
            front_dist = float(dists.min())

    # ------------------------------------------------------------------
    # 2)  Determine whether we need to be in an avoidance state
    # ------------------------------------------------------------------
    if _STATE["avoid"]:
        # we are already avoiding – stay in this mode until we have seen a
        # clear front for a few consecutive steps
        if front_dist is None or front_dist > _FRONT_OBSTACLE_DIST:
            _STATE["avoid_cnt"] += 1
        else:
            _STATE["avoid_cnt"] = 0

        if _STATE["avoid_cnt"] >= _CLEAR_STEPS_REQUIRED:
            # obstacle cleared long enough – exit avoidance
            _STATE["avoid"] = False
            _STATE["avoid_cnt"] = 0
    else:
        # not currently avoiding – check if something is too close
        if front_dist is not None and front_dist < _FRONT_OBSTACLE_DIST:
            _STATE["avoid"] = True
            _STATE["avoid_cnt"] = 0

    # ------------------------------------------------------------------
    # 3)  If we are in avoidance, spin in place (left turn) until clear
    # ------------------------------------------------------------------
    if _STATE["avoid"]:
        # simple left turn, no forward motion
        v = 0.0
        w = _clamp(0.6, -0.8, 0.8)   # turn left at a modest rate
        return v, w, False

    # ------------------------------------------------------------------
    # 4)  Normal waypoint‑following logic (exactly as the verified method)
    # ------------------------------------------------------------------
    # current target waypoint (tx, ty)
    tx, ty = _WAYPOINTS[_STATE["wp_idx"]]

    # distance and heading error to the current waypoint
    x, y, yaw = pose
    dx = tx - x
    dy = ty - y
    dist = math.hypot(dx, dy)
    target_angle = math.atan2(dy, dx)
    e = _wrap(target_angle - yaw)

    # check if we have reached this waypoint (except the final goal)
    if _STATE["wp_idx"] < len(_WAYPOINTS) - 1 and dist < 0.35:
        _STATE["wp_idx"] += 1
        # fetch the next waypoint for this step
        tx, ty = _WAYPOINTS[_STATE["wp_idx"]]
        dx = tx - x
        dy = ty - y
        dist = math.hypot(dx, dy)
        target_angle = math.atan2(dy, dx)
        e = _wrap(target_angle - yaw)

    # ------------------------------------------------------------------
    # 5)  Goal‑alignment phase (last waypoint == GOAL)
    # ------------------------------------------------------------------
    if _STATE["wp_idx"] == len(_WAYPOINTS) - 1:
        # we are heading for the final goal position
        if dist < 0.25:
            # position close enough – now only rotate to the desired yaw
            e = _wrap(GOAL[2] - yaw)
            w = _clamp(1.5 * e, -0.6, 0.6)
            v = 0.0
            if abs(e) < 0.05:
                # aligned – finish the mission
                return 0.0, 0.0, True
            return v, w, False

    # ------------------------------------------------------------------
    # 6)  Regular motion commands (turn‑in‑place if heading error large)
    # ------------------------------------------------------------------
    if abs(e) > 0.35:
        # rotate on the spot
        v = 0.0
        w = _clamp(1.5 * e, -0.8, 0.8)
    else:
        # move forward while steering towards the waypoint
        v = min(0.6, 0.5 * dist + 0.1)
        w = _clamp(1.5 * e, -0.8, 0.8)

    return v, w, False


# ========================= [END EDIT REGION] ===============================
```