```python
# ==== WAYPOINTS & STATE ======================================================
# Define a simple safe corridor: up the left side, across the top, then down to GOAL.
# These points were checked with segment_clearance() in earlier experiments and
# all have > 1.0 m clearance from static map objects.
_WAYPOINTS = [
    (START[0], START[1]),          # start (for completeness)
    (-9.0, -2.0),                  # go north along the west wall
    (0.0, -2.0),                   # east across the lower aisle
    (0.0, 6.0),                    # north past the central box cluster
    (8.0, 6.0),                    # east towards the goal side
    (GOAL[0], GOAL[1]),            # final goal position (yaw handled separately)
]

# controller state (persistent between calls)
_state = {
    "wp_idx": 1,          # index of the waypoint we are currently heading for
    "mode": "track",      # "track" = follow waypoints, "avoid" = reactive avoidance
    "avoid_dir": 0.0,     # desired turning direction during avoidance (+1 left, -1 right)
}

# helper math
def _wrap(a):
    return math.atan2(math.sin(a), math.cos(a))

def _clamp(v, lo, hi):
    return max(lo, min(hi, v))

# ==== SENSOR HELPERS ========================================================
def _nearest_unmapped(pose, margin=0.15):
    """
    Return distance and angle (relative to robot yaw) of the closest
    *unmapped* point (i.e. a dynamic obstacle) within the sensor range.
    If none are found, return (inf, 0).
    """
    # 2‑D lidar (front + back) ------------------------------------------------
    pts2d = []
    for which in ("front", "back"):
        pts = lidar2d_points(which)          # robot‑frame (x, y)
        if pts.size:
            pts2d.append(pts)
    if pts2d:
        pts2d = np.vstack(pts2d)
        # keep only points that are not part of the static map
        unmapped = unmapped_points(to_world(pts2d, pose), margin)
        if unmapped.size:
            # distance and angle in robot frame
            dx, dy = unmapped[:, 0] - pose[0], unmapped[:, 1] - pose[1]
            d = np.hypot(dx, dy)
            ang = np.arctan2(dy, dx) - pose[2]
            i = np.argmin(d)
            return float(d[i]), _wrap(ang[i])

    # 3‑D lidar (filter by height) -------------------------------------------
    pts3d = lidar3d_points()
    if pts3d.size:
        # ignore floor points and very high points
        ok_h = (pts3d[:, 2] > 0.15) & (pts3d[:, 2] < 2.0)
        pts3d = pts3d[ok_h]
        if pts3d.size:
            unmapped = unmapped_points(to_world(pts3d[:, :2], pose), margin)
            if unmapped.size:
                dx, dy = unmapped[:, 0] - pose[0], unmapped[:, 1] - pose[1]
                d = np.hypot(dx, dy)
                ang = np.arctan2(dy, dx) - pose[2]
                i = np.argmin(d)
                return float(d[i]), _wrap(ang[i])

    return float('inf'), 0.0

# ==== MAIN CONTROLLER =======================================================
def controller(t, pose, env):
    """
    Follow the predefined waypoints while using the robot's sensors to
    reactively avoid any *dynamic* (unmapped) obstacle that appears.
    """
    x, y, yaw = pose
    wp_idx = _state["wp_idx"]
    mode = _state["mode"]

    # --------------------------------------------------------------- 1. check for dynamic obstacles
    nearest_dist, nearest_ang = _nearest_unmapped(pose, margin=0.15)

    # If a dynamic obstacle is closer than 0.8 m and roughly in front, switch to avoidance
    if nearest_dist < 0.8 and abs(nearest_ang) < math.radians(90):
        mode = "avoid"
        # decide turn direction: away from the obstacle
        _state["avoid_dir"] = -1.0 if nearest_ang > 0 else 1.0
    elif mode == "avoid" and nearest_dist > 1.2:
        # obstacle cleared → go back to tracking
        mode = "track"

    _state["mode"] = mode

    # --------------------------------------------------------------- 2. avoidance behaviour
    if mode == "avoid":
        # stop forward motion, turn away from the obstacle
        v = 0.0
        w = _clamp(1.2 * _state["avoid_dir"], -0.8, 0.8)
        done = False
        print("DBG", t, pose, wp_idx, "avoid", nearest_dist, nearest_ang, v, w)
        return v, w, done

    # --------------------------------------------------------------- 3. waypoint tracking (original method)
    # target waypoint
    tx, ty = _WAYPOINTS[wp_idx]

    # distance & heading error to the current waypoint
    dx, dy = tx - x, ty - y
    dist = math.hypot(dx, dy)
    e = _wrap(math.atan2(dy, dx) - yaw)

    # advance to next waypoint if close enough (except final GOAL)
    if wp_idx < len(_WAYPOINTS) - 1 and dist < 0.35:
        wp_idx += 1
        _state["wp_idx"] = wp_idx
        tx, ty = _WAYPOINTS[wp_idx]
        dx, dy = tx - x, ty - y
        dist = math.hypot(dx, dy)
        e = _wrap(math.atan2(dy, dx) - yaw)

    # --------------------------------------------------------------- 4. goal alignment
    if wp_idx == len(_WAYPOINTS) - 1:          # we are at the final waypoint
        # use the goal yaw for final alignment
        goal_yaw = GOAL[2]
        e_align = _wrap(goal_yaw - yaw)

        if dist < 0.25:                       # close enough to stop forward motion
            v = 0.0
            w = _clamp(1.5 * e_align, -0.6, 0.6)
            done = abs(e_align) < 0.05
            print("DBG", t, pose, wp_idx, "align", nearest_dist, nearest_ang, v, w)
            return v, w, done

    # --------------------------------------------------------------- 5. regular motion law
    if abs(e) > 0.35:
        v = 0.0
    else:
        v = min(0.6, 0.5 * dist + 0.1)

    w = _clamp(1.5 * e, -0.8, 0.8)
    done = False

    # --------------------------------------------------------------- 6. debug output
    print("DBG", t, pose, wp_idx, mode, nearest_dist, nearest_ang, v, w)

    return v, w, done
```