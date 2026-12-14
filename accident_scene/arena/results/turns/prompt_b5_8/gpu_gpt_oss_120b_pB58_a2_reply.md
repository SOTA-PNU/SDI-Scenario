[EDIT REGION] mission controller - modify ONLY this block
# ===========================================================================

# Global state variables
_path = None            # List of (x, y) waypoints from START to GOAL
_wp_idx = 0             # Current waypoint index

SAFE_CLEARANCE = 1.0          # Minimum clearance from static map (m)
DYNAMIC_OBSTACLE_DIST = 1.5   # Distance threshold for reactive steering (m)
AVOID_ANGLE_RAD = 0.5         # +/- angle window for considering obstacle ahead (rad)

def _grid_coords(x, y, step, wx0, wy0):
    return int(round((x - wx0) / step)), int(round((y - wy0) / step))

def _cell_center(ix, iy, step, wx0, wy0):
    return wx0 + ix * step, wy0 + iy * step

def _neighbors(ix, iy):
    for dx, dy in ((1, 0), (-1, 0), (0, 1), (0, -1),
                   (1, 1), (1, -1), (-1, 1), (-1, -1)):
        yield ix + dx, iy + dy

def _heuristic(x, y, gx, gy):
    return math.hypot(gx - x, gy - y)

def _reconstruct_path(came_from, current):
    path = []
    while current in came_from:
        path.append(current)
        current = came_from[current]
    path.reverse()
    return path

def _plan_path():
    wx0, wx1, wy0, wy1 = WALLS
    step = 0.5
    sx, sy = _grid_coords(START[0], START[1], step, wx0, wy0)
    gx, gy = _grid_coords(GOAL[0], GOAL[1], step, wx0, wy0)
    open_set = []
    heapq.heappush(open_set, (0.0, 0.0, (sx, sy)))
    g_score = {(sx, sy): 0.0}
    came_from = {}
    while open_set:
        _, cur_g, (cx, cy) = heapq.heappop(open_set)
        if (cx, cy) == (gx, gy):
            raw = _reconstruct_path(came_from, (cx, cy))
            raw.insert(0, (sx, sy))
            world = [_cell_center(ix, iy, step, wx0, wy0) for ix, iy in raw]
            world[-1] = (GOAL[0], GOAL[1])
            return world
        for nx, ny in _neighbors(cx, cy):
            wx, wy = _cell_center(nx, ny, step, wx0, wy0)
            if not (wx0 <= wx <= wx1 and wy0 <= wy <= wy1):
                continue
            if map_clearance(wx, wy) < SAFE_CLEARANCE:
                continue
            cur_wx, cur_wy = _cell_center(cx, cy, step, wx0, wy0)
            if segment_clearance((cur_wx, cur_wy), (wx, wy)) < SAFE_CLEARANCE:
                continue
            tentative_g = cur_g + math.hypot(wx - cur_wx, wy - cur_wy)
            if (nx, ny) not in g_score or tentative_g < g_score[(nx, ny)]:
                g_score[(nx, ny)] = tentative_g
                f = tentative_g + _heuristic(wx, wy, GOAL[0], GOAL[1])
                heapq.heappush(open_set, (f, tentative_g, (nx, ny)))
                came_from[(nx, ny)] = (cx, cy)
    return None

def controller(t, pose, env):
    global _path, _wp_idx
    _BASE_DBG_STATE["t"] = t

    # 1) Initialise static path (once)
    if _path is None:
        _path = _plan_path()
        if _path is None:
            print("DBG path planning failed")
            return 0.0, 0.0, True
        print(f"DBG path planned pts={len(_path)}")
        _wp_idx = 0

    # 2) Detect dynamic obstacles ahead within a cone
    front = lidar2d_points("front")
    back = lidar2d_points("back")
    if front.size == 0 and back.size == 0:
        dyn_min = float('inf')
        dyn_angle = 0.0
    else:
        pts_robot = np.vstack([front, back]) if front.size and back.size else (front if front.size else back)
        angles = np.arctan2(pts_robot[:, 1], pts_robot[:, 0])
        cone_mask = (pts_robot[:, 0] > 0) & (np.abs(angles) < AVOID_ANGLE_RAD)
        cone_pts = pts_robot[cone_mask]
        if cone_pts.size == 0:
            dyn_min = float('inf')
            dyn_angle = 0.0
        else:
            dists = np.hypot(cone_pts[:, 0], cone_pts[:, 1])
            idx = int(np.argmin(dists))
            dyn_min = float(dists[idx])
            dyn_angle = float(angles[cone_mask][idx])

    # 3) Reactive steering around close dynamic obstacles
    if dyn_min < DYNAMIC_OBSTACLE_DIST:
        w = -0.8 if dyn_angle > 0 else 0.8
        v = 0.1
        print(f"DBG avoid steer dyn {dyn_min:.2f} angle {dyn_angle:.2f} at t={t:.2f}")
        return v, w, False

    # 4) Follow static path (reference controller)
    x, y, yaw = pose
    tx, ty = _path[_wp_idx]
    dx, dy = tx - x, ty - y
    dist = math.hypot(dx, dy)
    e = math.atan2(dy, dx) - yaw
    e = math.atan2(math.sin(e), math.cos(e))

    if _wp_idx < len(_path) - 1 and dist < 0.35:
        _wp_idx += 1
        tx, ty = _path[_wp_idx]
        dx, dy = tx - x, ty - y
        dist = math.hypot(dx, dy)
        e = math.atan2(dy, dx) - yaw
        e = math.atan2(math.sin(e), math.cos(e))

    # final alignment
    if _wp_idx == len(_path) - 1:
        if dist < 0.25:
            goal_yaw = GOAL[2]
            e_align = math.atan2(math.sin(goal_yaw - yaw), math.cos(goal_yaw - yaw))
            if abs(e_align) < 0.05:
                print(f"DBG goal reached t={t:.2f} pose={pose}")
                return 0.0, 0.0, True
            w = max(-0.6, min(0.6, 1.5 * e_align))
            print(f"DBG aligning t={t:.2f} e={e_align:.2f} cmd=(0.0,{w:.2f})")
            return 0.0, w, False

    if abs(e) > 0.35:
        v = 0.0
    else:
        v = min(0.6, 0.5 * dist + 0.1)
    w = max(-0.8, min(0.8, 1.5 * e))
    print(f"DBG t={t:.2f} pose={pose} wp_idx={_wp_idx} dist={dist:.2f} e={e:.2f} dyn_min={dyn_min:.2f} cmd=({v:.2f},{w:.2f})")
    return v, w, False

# ========================= [END EDIT REGION] ===============================