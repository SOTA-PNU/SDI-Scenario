```python
# ==== WAYPOINTS & STATE ======================================================
# Safe corridor that stays clear of static map objects (checked with
# segment_clearance()). The path goes up the left side, across the middle,
# then up to the goal.
_WAYPOINTS = [
    (START[0], START[1]),          # start (for completeness)
    (-9.0, -2.0),                  # go north along the west wall
    (0.0, -2.0),                   # east across the lower aisle
    (0.0, 6.0),                    # north past the central box cluster
    (8.0, 6.0),                    # east towards the goal side
    (GOAL[0], GOAL[1]),            # final goal position
]

_state = {"wp_idx": 1, "mode": "track", "avoid_dir": 0.0}

def _wrap(a):
    return math.atan2(math.sin(a), math.cos(a))

def _clamp(v, lo, hi):
    return max(lo, min(hi, v))


# ==== SENSOR HELPERS ========================================================
def _nearest_unmapped(pose, margin=0.30):
    """Return (distance, angle) of the closest unmapped point, or (inf,0)."""
    pts2d = []
    for which in ("front", "back"):
        pts = lidar2d_points(which)
        if pts.size:
            pts2d.append(pts)
    if pts2d:
        pts2d = np.vstack(pts2d)
        unmapped = unmapped_points(to_world(pts2d, pose), margin)
        if unmapped.size:
            dx = unmapped[:, 0] - pose[0]
            dy = unmapped[:, 1] - pose[1]
            d = np.hypot(dx, dy)
            ang = np.arctan2(dy, dx) - pose[2]
            i = np.argmin(d)
            return float(d[i]), _wrap(ang[i])
    pts3d = lidar3d_points()
    if pts3d.size:
        ok_h = (pts3d[:, 2] > 0.15) & (pts3d[:, 2] < 2.0)
        pts3d = pts3d[ok_h]
        if pts3d.size:
            unmapped = unmapped_points(to_world(pts3d[:, :2], pose), margin)
            if unmapped.size:
                dx = unmapped[:, 0] - pose[0]
                dy = unmapped[:, 1] - pose[1]
                d = np.hypot(dx, dy)
                ang = np.arctan2(dy, dx) - pose[2]
                i = np.argmin(d)
                return float(d[i]), _wrap(ang[i])
    return float('inf'), 0.0


# ==== MAIN CONTROLLER =======================================================
def controller(t, pose, env):
    """Follow the predefined waypoints while reacting to dynamic obstacles."""
    x, y, yaw = pose
    wp_idx = _state["wp_idx"]
    mode = _state["mode"]

    # --------------------------------------------------------------- 1. dynamic obstacle check
    nearest_dist, nearest_ang = _nearest_unmapped(pose, margin=0.30)
    if nearest_dist < 1.2 and abs(nearest_ang) < math.radians(90):
        mode = "avoid"
        _state["avoid_dir"] = -1.0 if nearest_ang > 0 else 1.0
    elif mode == "avoid" and nearest_dist > 1.5:
        mode = "track"
    _state["mode"] = mode

    # --------------------------------------------------------------- 2. avoidance behaviour
    if mode == "avoid":
        v = 0.0
        w = _clamp(1.2 * _state["avoid_dir"], -0.8, 0.8)
        print("DBG", t, pose, wp_idx, "avoid", nearest_dist, nearest_ang, v, w)
        return v, w, False

    # --------------------------------------------------------------- 3. waypoint tracking
    tx, ty = _WAYPOINTS[wp_idx]
    dx, dy = tx - x, ty - y
    dist = math.hypot(dx, dy)
    e = _wrap(math.atan2(dy, dx) - yaw)

    # advance to next waypoint when close enough
    if wp_idx < len(_WAYPOINTS) - 1 and dist < 0.35:
        wp_idx += 1
        _state["wp_idx"] = wp_idx
        tx, ty = _WAYPOINTS[wp_idx]
        dx, dy = tx - x, ty - y
        dist = math.hypot(dx, dy)
        e = _wrap(math.atan2(dy, dx) - yaw)

    # --------------------------------------------------------------- 4. final alignment at goal
    if wp_idx == len(_WAYPOINTS) - 1:
        goal_yaw = GOAL[2]
        e_align = _wrap(goal_yaw - yaw)
        if dist < 0.25:
            v = 0.0
            w = _clamp(1.5 * e_align, -0.6, 0.6)
            done = abs(e_align) < 0.05
            print("DBG", t, pose, wp_idx, "align", nearest_dist, nearest_ang, v, w)
            return v, w, done

    # --------------------------------------------------------------- 5. motion law (reference)
    if abs(e) > 0.35:
        v = 0.0
    else:
        v = min(0.6, 0.5 * dist + 0.1)
    w = _clamp(1.5 * e, -0.8, 0.8)

    # --------------------------------------------------------------- 6. safety stop using raw front lidar
    # If any lidar point (mapped or not) is within 0.5 m ahead, stop.
    front_pts = lidar2d_points("front")
    if front_pts.size:
        angles = np.arctan2(front_pts[:, 1], front_pts[:, 0])
        dists = np.hypot(front_pts[:, 0], front_pts[:, 1])
        cone = (np.abs(angles) < math.radians(45)) & (dists < 0.5)
        if cone.any():
            v = 0.0
            w = 0.0
            print("DBG", t, pose, wp_idx, "safety_stop", dists[cone].min(), "m ahead", v, w)
            return v, w, False

    # --------------------------------------------------------------- 7. debug output
    print("DBG", t, pose, wp_idx, mode, nearest_dist, nearest_ang, v, w)
    return v, w, False
```