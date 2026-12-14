```python
# [EDIT REGION] mission controller - modify ONLY this block
# ===========================================================================

# ----------------------------------------------------------------------
# Waypoint list (x, y). The last waypoint is the GOAL position.
# ----------------------------------------------------------------------
_WAYPOINTS = [
    (-5.0, -9.0),   # east of the start, south of low boxes
    (-5.0, 5.5),    # north corridor clear of central obstacles
    (5.0, 5.5),     # east across open area
    (5.0, 14.5),    # north, west of the large box 06
    (GOAL[0], GOAL[1]),
]

# ----------------------------------------------------------------------
# Simple state holder – persists between controller() calls.
# ----------------------------------------------------------------------
_state = {"wp_idx": 0, "avoid": False, "avoid_dir": 0.0}


def _wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


def _clamp(v, lo, hi):
    return max(lo, min(v, hi))


def controller(t, pose, env):
    """
    Waypoint follower with a lightweight lidar‑based avoidance.

    All 2D lidar points are filtered through ``unmapped_points`` (margin 0.5 m)
    to keep only points belonging to moving objects.  If any such point is
    closer than ``SAFE_DIST`` in the forward half‑plane (±90°), the robot stops
    and rotates away from the average bearing of those points.  The chosen
    waypoints keep a >1.2 m clearance from all static map objects, so this
    conservative avoidance is sufficient for the moving arena objects.
    """
    SAFE_DIST = 0.8          # start avoidance when any unmapped point is this close
    MAX_TURN = 0.8
    WAYPOINT_TOL = 0.35
    ALIGN_TOL = 0.05
    FRONT_ANGLE = math.pi / 2  # consider points within ±90° of the robot front

    # --------------------------------------------------------------
    # 1) Gather lidar points and transform to world coordinates
    # --------------------------------------------------------------
    pts_front = lidar2d_points("front")
    pts_back = lidar2d_points("back")
    pts_robot = np.vstack([pts_front, pts_back]) if pts_front.size else pts_back
    pts_world = to_world(pts_robot, pose) if pts_robot.size else np.zeros((0, 2))

    # Keep only points that are not part of the static map (moving objects)
    unmapped = unmapped_points(pts_world, margin=0.5)

    # --------------------------------------------------------------
    # 2) Proximity avoidance using points in the forward sector
    # --------------------------------------------------------------
    avoid_now = False
    avoid_dir = 0.0
    if unmapped.shape[0]:
        dx = unmapped[:, 0] - pose[0]
        dy = unmapped[:, 1] - pose[1]
        c, s = math.cos(-pose[2]), math.sin(-pose[2])
        local_x = c * dx - s * dy
        local_y = s * dx + c * dy
        r = np.hypot(local_x, local_y)
        theta = np.arctan2(local_y, local_x)
        mask = (r < SAFE_DIST) & (np.abs(theta) < FRONT_ANGLE)
        if np.any(mask):
            avoid_now = True
            mean_angle = np.mean(theta[mask])
            avoid_dir = -_clamp(2.0 * mean_angle, -MAX_TURN, MAX_TURN)

    # --------------------------------------------------------------
    # 3) Maintain avoidance state
    # --------------------------------------------------------------
    if _state["avoid"]:
        if not avoid_now:
            _state["avoid"] = False
    else:
        if avoid_now:
            _state["avoid"] = True
            _state["avoid_dir"] = avoid_dir

    if _state["avoid"]:
        return 0.0, _state["avoid_dir"], False

    # --------------------------------------------------------------
    # 4) Pure‑pursuit waypoint tracking (reference method)
    # --------------------------------------------------------------
    wp_idx = _state["wp_idx"]
    tx, ty = _WAYPOINTS[wp_idx]
    dx = tx - pose[0]
    dy = ty - pose[1]
    dist = math.hypot(dx, dy)
    target_yaw = math.atan2(dy, dx)
    e = _wrap(target_yaw - pose[2])

    # Advance to next waypoint when close enough (except final goal)
    if wp_idx < len(_WAYPOINTS) - 1 and dist < WAYPOINT_TOL:
        _state["wp_idx"] = wp_idx + 1
        wp_idx = _state["wp_idx"]
        tx, ty = _WAYPOINTS[wp_idx]
        dx = tx - pose[0]
        dy = ty - pose[1]
        dist = math.hypot(dx, dy)
        target_yaw = math.atan2(dy, dx)
        e = _wrap(target_yaw - pose[2])

    # --------------------------------------------------------------
    # 5) Final goal handling (alignment & termination)
    # --------------------------------------------------------------
    if wp_idx == len(_WAYPOINTS) - 1:
        if dist < 0.25:
            e_align = _wrap(GOAL[2] - pose[2])
            w_align = _clamp(1.5 * e_align, -0.6, 0.6)
            if abs(e_align) < ALIGN_TOL:
                return 0.0, 0.0, True
            return 0.0, w_align, False

    # --------------------------------------------------------------
    # 6) Regular pursuit law (same as reference)
    # --------------------------------------------------------------
    if abs(e) > 0.35:
        v = 0.0
        w = _clamp(1.5 * e, -0.8, 0.8)
    else:
        v = min(0.6, 0.5 * dist + 0.1)
        w = _clamp(1.5 * e, -0.8, 0.8)

    # --------------------------------------------------------------
    # 7) Debug output (visible in harness logs)
    # --------------------------------------------------------------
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
            "obs_cnt": int(unmapped.shape[0]),
        },
    )

    return v, w, False

# ========================= [END EDIT REGION] ===============================
```