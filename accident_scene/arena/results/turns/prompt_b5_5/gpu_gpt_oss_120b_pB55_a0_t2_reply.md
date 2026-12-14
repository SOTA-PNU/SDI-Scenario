def controller(t, pose, env):
    """Waypoint controller with simple lidar‑based avoidance.
    The waypoint corridor stays well clear of all static map objects, in
    particular it routes north of box 06 (x≈7.6 m, y≈13.4 m) before turning
    west to the goal.  Any lidar return (2D or 3D) that lies within a safety
    radius is treated as a dynamic obstacle and triggers a slow avoidance
    manoeuvre.
    """
    import math, numpy as np

    # -----------------------------------------------------------------
    # One‑time initialisation
    # -----------------------------------------------------------------
    global _WAYPOINTS, _state
    if '_WAYPOINTS' not in globals():
        # Waypoints (start → safe corridor → goal)
        _WAYPOINTS = [
            (START[0], START[1]),          # 0 start
            (-9.0, -5.0),                  # 1 move north along left wall
            (-4.0, -5.0),                  # 2 east, clear first column of boxes
            (-4.0,  0.0),                  # 3 north, between central pallets
            (-4.0,  6.0),                  # 4 north, above box 03 (y ≥ 4.2)
            ( 2.0,  6.0),                  # 5 east, stay above box 03
            ( 4.0,  9.0),                  # 6 east‑north diagonal, bypass box 07
            ( 4.0, 12.0),                  # 7 north, clear lower rack area
            (10.0, 12.0),                  # 8 east of box 06
            (10.0, 15.0),                  # 9 north of box 06
            ( GOAL[0], GOAL[1]),           #10 final goal position
        ]
        _state = {"idx": 0, "mode": "normal"}

    # -----------------------------------------------------------------
    def wrap(a):
        return math.atan2(math.sin(a), math.cos(a))

    def clamp(v, lo, hi):
        return max(lo, min(hi, v))

    # -----------------------------------------------------------------
    # Sensor acquisition
    # -----------------------------------------------------------------
    front_pts = lidar2d_points("front")
    back_pts  = lidar2d_points("back")
    if front_pts.size and back_pts.size:
        lidar2d = np.vstack([front_pts, back_pts])
    else:
        lidar2d = front_pts if front_pts.size else back_pts

    lidar3d = lidar3d_points()
    if lidar3d.size:
        height_mask = (lidar3d[:, 2] >= 0.1) & (lidar3d[:, 2] <= 2.0)
        lidar3d = lidar3d[height_mask]

    # -----------------------------------------------------------------
    # Dynamic obstacle detection (any point within safety radius)
    # -----------------------------------------------------------------
    safety_radius = 0.8
    close_candidates = []
    if lidar2d.size:
        d2 = np.linalg.norm(lidar2d[:, :2], axis=1)
        close_candidates.append(lidar2d[d2 < safety_radius])
    if lidar3d.size:
        d3 = np.linalg.norm(lidar3d[:, :2], axis=1)
        close_candidates.append(lidar3d[d3 < safety_radius][:, :2])

    nonempty = [c for c in close_candidates if c.size]
    if nonempty:
        close_pts = np.vstack(nonempty)
    else:
        close_pts = np.zeros((0, 2))

    # -----------------------------------------------------------------
    # State handling
    # -----------------------------------------------------------------
    idx = _state["idx"]
    mode = _state["mode"]
    tx, ty = _WAYPOINTS[idx + 1]
    x, y, yaw = pose
    dx, dy = tx - x, ty - y
    dist = math.hypot(dx, dy)
    e = wrap(math.atan2(dy, dx) - yaw)

    # -----------------------------------------------------------------
    # Avoidance
    # -----------------------------------------------------------------
    if close_pts.shape[0] > 0:
        mode = "avoid"
        angles = np.arctan2(close_pts[:, 1], close_pts[:, 0])
        mean_angle = math.atan2(np.mean(np.sin(angles)), np.mean(np.cos(angles)))
        w = clamp(-1.0 * mean_angle, -0.8, 0.8)   # turn opposite to obstacle
        v = 0.1                                   # crawl forward slowly
    else:
        mode = "normal"
        if idx < len(_WAYPOINTS) - 2:               # not at final waypoint yet
            if dist < 0.35:
                _state["idx"] = idx + 1
                idx += 1
                tx, ty = _WAYPOINTS[idx + 1]
                dx, dy = tx - x, ty - y
                dist = math.hypot(dx, dy)
                e = wrap(math.atan2(dy, dx) - yaw)

            if abs(e) > 0.35:                     # rotate in place
                v = 0.0
                w = clamp(1.5 * e, -0.8, 0.8)
            else:                                 # move forward
                v = min(0.6, 0.5 * dist + 0.1)
                w = clamp(1.5 * e, -0.8, 0.8)
        else:                                       # final alignment at GOAL
            goal_yaw = GOAL[2]
            e_align = wrap(goal_yaw - yaw)
            if abs(e_align) < 0.05:
                print("DBG", t, pose, idx, mode,
                      round(dist, 2), round(e, 3), 0.0, 0.0)
                return 0.0, 0.0, True
            v = 0.0
            w = clamp(1.5 * e_align, -0.6, 0.6)

    # -----------------------------------------------------------------
    _state["mode"] = mode
    min_dist = float(np.min(np.linalg.norm(lidar2d[:, :2], axis=1))
                    if lidar2d.size else 999.0)
    print("DBG", t, pose, idx, mode,
          round(min_dist, 2), round(e, 3), round(v, 2), round(w, 2))
    return v, w, False