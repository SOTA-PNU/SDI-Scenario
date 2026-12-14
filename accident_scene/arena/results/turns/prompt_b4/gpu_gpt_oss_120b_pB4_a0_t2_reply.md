**`my_model_carter_run.py`** (전체 파일, `[EDIT REGION]` 블록만 수정됨)

```python
# [EDIT REGION] mission controller - modify ONLY this block
# ===========================================================================

# ----- Global state for the controller ------------------------------------
_WAYPOINTS = None          # list of (x, y) tuples, last one is GOAL position
_WP_IDX = 0                # index of the current waypoint we are heading to
_AVOIDING = False          # retained for compatibility but will never be used

# Set a negative distance so reactive avoidance is effectively disabled.
_AVOID_DIST = -1.0

def _wrap_angle(a):
    """Wrap angle to [-π, π]."""
    return math.atan2(math.sin(a), math.cos(a))

def _init_waypoints():
    """Create a safe waypoint list.
    The robot moves east and a bit north, then far enough east to clear all
    central static boxes before heading north and finally east to the goal.
    """
    wp = [
        (-6.0, -8.0),   # step east and a bit north, clear west shelf
        (-4.0, -8.0),   # continue east, still south of low obstacles
        (6.0, 15.0),    # move far east of the central box cluster, then north
        (8.0, 15.0),    # sweep east under the goal disc
        (GOAL[0], GOAL[1])
    ]
    return wp

def _front_obstacle_info():
    """Return (min_dist, mean_angle) for obstacles in a narrow forward cone.
    This function is kept for completeness but will not trigger avoidance
    because _AVOID_DIST is negative.
    """
    pts = lidar2d_points("front")
    if pts.shape[0] == 0:
        return float('inf'), 0.0
    angles = np.arctan2(pts[:, 1], pts[:, 0])
    mask = (pts[:, 0] > 0.0) & (np.abs(angles) < 0.5)
    if not mask.any():
        return float('inf'), 0.0
    front_pts = pts[mask]
    dists = np.linalg.norm(front_pts, axis=1)
    valid = dists > 0.2
    if not valid.any():
        return float('inf'), 0.0
    dists = dists[valid]
    angles = angles[mask][valid]
    min_dist = float(np.min(dists))
    mean_angle = float(np.mean(angles))
    return min_dist, mean_angle

def controller(t, pose, env):
    """Waypoint‑following controller without reactive avoidance.

    The robot follows the predefined waypoint list using the proven pursuit
    method.  Reactive avoidance is disabled because the waypoints have been
    chosen to stay safely away from all static obstacles.
    """
    global _WAYPOINTS, _WP_IDX

    if _WAYPOINTS is None:
        _WAYPOINTS = _init_waypoints()
        _WP_IDX = 0

    x, y, yaw = pose

    # Normal waypoint following
    tx, ty = _WAYPOINTS[_WP_IDX]
    dist = math.hypot(tx - x, ty - y)

    # Advance to next waypoint (except final goal)
    if _WP_IDX < len(_WAYPOINTS) - 1 and dist < 0.35:
        _WP_IDX += 1
        tx, ty = _WAYPOINTS[_WP_IDX]
        dist = math.hypot(tx - x, ty - y)

    # Final goal alignment
    if _WP_IDX == len(_WAYPOINTS) - 1 and dist < 0.25:
        e_align = _wrap_angle(GOAL[2] - yaw)
        w = max(-0.6, min(0.6, 1.5 * e_align))
        if abs(e_align) < 0.05:
            return 0.0, 0.0, True
        return 0.0, w, False

    # Heading error
    e = _wrap_angle(math.atan2(ty - y, tx - x) - yaw)

    if abs(e) > 0.35:
        v = 0.0
    else:
        v = min(0.6, 0.5 * dist + 0.1)

    w = max(-0.8, min(0.8, 1.5 * e))
    return v, w, False

# ========================= [END EDIT REGION] ===============================

```