```python
# [EDIT REGION] mission controller - modify ONLY this block
# ===========================================================================

# Global state for path planning and waypoint tracking
_path = None          # List of (x, y) waypoints from START to GOAL
_wp_idx = 0           # Index of the current waypoint we are heading to
_min_clearance = 0.8  # Desired clearance from static map (meters)
_initialized = False


def _plan_path(start, goal):
    """Plan a collision‑free polyline using A* on a coarse grid.
    Returns a list of (x, y) points including start and goal.
    """
    margin = 2.0
    min_x = min(start[0], goal[0]) - margin
    max_x = max(start[0], goal[0]) + margin
    min_y = min(start[1], goal[1]) - margin
    max_y = max(start[1], goal[1]) + margin
    res = 0.5  # grid resolution (m)

    def to_idx(x, y):
        return int(round((x - min_x) / res)), int(round((y - min_y) / res))

    def to_world_idx(ix, iy):
        return min_x + ix * res, min_y + iy * res

    start_ix = to_idx(*start[:2])
    goal_ix = to_idx(*goal[:2])

    open_set = []
    heapq.heappush(open_set, (0.0, start_ix))
    came_from = {}
    g_score = {start_ix: 0.0}
    clearance_cache = {}

    def cell_clearance(ix, iy):
        key = (ix, iy)
        if key in clearance_cache:
            return clearance_cache[key]
        wx, wy = to_world_idx(ix, iy)
        c = map_clearance(wx, wy)
        clearance_cache[key] = c
        return c

    def heuristic(ix, iy):
        wx, wy = to_world_idx(ix, iy)
        return math.hypot(wx - goal[0], wy - goal[1])

    moves = [(-1, -1), (-1, 0), (-1, 1), (0, -1), (0, 1), (1, -1), (1, 0), (1, 1)]

    while open_set:
        _, current = heapq.heappop(open_set)
        if current == goal_ix:
            # reconstruct path
            path = []
            cur = current
            while cur != start_ix:
                path.append(to_world_idx(*cur))
                cur = came_from[cur]
            path.append(start[:2])
            path.reverse()
            return path
        cx, cy = current
        for dx, dy in moves:
            nx, ny = cx + dx, cy + dy
            wx, wy = to_world_idx(nx, ny)
            if not (min_x <= wx <= max_x and min_y <= wy <= max_y):
                continue
            if cell_clearance(nx, ny) < _min_clearance:
                continue
            if cell_clearance(cx, cy) < _min_clearance:
                continue
            if segment_clearance((cx * res + min_x, cy * res + min_y),
                                 (nx * res + min_x, ny * res + min_y)) < _min_clearance:
                continue
            tentative_g = g_score[current] + math.hypot(dx, dy) * res
            neighbor = (nx, ny)
            if tentative_g < g_score.get(neighbor, float('inf')):
                came_from[neighbor] = current
                g_score[neighbor] = tentative_g
                f = tentative_g + heuristic(nx, ny)
                heapq.heappush(open_set, (f, neighbor))
    return None


def _initialise(pose):
    global _path, _wp_idx, _initialized
    start_pt = (pose[0], pose[1])
    goal_pt = (GOAL[0], GOAL[1])
    _path = _plan_path(start_pt, goal_pt)
    if _path is None:
        _path = [start_pt, goal_pt]
    _wp_idx = 1  # first waypoint after start
    _initialized = True
    total_len = sum(math.hypot(_path[i+1][0] - _path[i][0],
                              _path[i+1][1] - _path[i][1]) for i in range(len(_path)-1))
    min_seg_clear = min(segment_clearance(_path[i], _path[i+1]) for i in range(len(_path)-1))
    print(f"DBG path pts={len(_path)} len={total_len:.2f} min_clear={min_seg_clear:.2f}")


def _dynamic_obstacle_ahead(pose, target):
    """Detect unmapped (dynamic) points that are too close to the line segment
    from the robot to the target waypoint.
    Returns (wait_flag, nearest_point, distance).
    """
    pts2d = np.vstack([lidar2d_points('front'), lidar2d_points('back')])
    pts3d = lidar3d_points()
    if pts3d.size:
        pts3d = pts3d[(pts3d[:, 2] > 0.1) & (pts3d[:, 2] < 2.0)][:, :2]
    pts = np.concatenate([pts2d, pts3d]) if pts2d.size else pts3d
    if pts.shape[0] == 0:
        return False, None, None
    pts_w = to_world(pts, pose)
    dyn = unmapped_points(pts_w, margin=0.2)
    if dyn.shape[0] == 0:
        return False, None, None
    p = np.array([pose[0], pose[1]])
    q = np.array([target[0], target[1]])
    v = q - p
    seg_len2 = np.dot(v, v)
    if seg_len2 < 1e-6:
        dists = np.linalg.norm(dyn - p, axis=1)
        idx = dists.argmin()
        return dists[idx] < 0.6, dyn[idx], dists[idx]
    t = np.clip(np.dot(dyn - p, v) / seg_len2, 0.0, 1.0)
    proj = p + t[:, None] * v
    perp = np.linalg.norm(dyn - proj, axis=1)
    close_mask = (perp < 0.5) | (np.linalg.norm(dyn - p, axis=1) < 0.6)
    if close_mask.any():
        idx = np.where(close_mask)[0][0]
        nearest = dyn[idx]
        dist = np.linalg.norm(nearest - p)
        return True, nearest, dist
    return False, None, None


def controller(t, pose, env):
    global _initialized, _wp_idx, _path
    _BASE_DBG_STATE["t"] = t
    if not _initialized:
        _initialise(pose)

    # Final waypoint (goal) handling
    if _wp_idx == len(_path) - 1:
        dxg = GOAL[0] - pose[0]
        dyg = GOAL[1] - pose[1]
        dist_to_goal = math.hypot(dxg, dyg)
        if dist_to_goal < 0.25:
            e = math.atan2(math.sin(GOAL[2] - pose[2]), math.cos(GOAL[2] - pose[2]))
            if abs(e) < 0.05:
                print(f"DBG aligned dist={dist_to_goal:.2f} e={e:.3f} DONE")
                return 0.0, 0.0, True
            w = max(-0.4, min(0.4, 1.5 * e))
            print(f"DBG aligning e={e:.3f} w={w:.3f}")
            return 0.0, w, False

    # Current target waypoint
    tx, ty = _path[_wp_idx]
    dx = tx - pose[0]
    dy = ty - pose[1]
    dist = math.hypot(dx, dy)
    target_yaw = math.atan2(dy, dx)
    e = math.atan2(math.sin(target_yaw - pose[2]), math.cos(target_yaw - pose[2]))

    # Dynamic obstacle check
    wait, nearest_pt, nearest_dist = _dynamic_obstacle_ahead(pose, (tx, ty))
    if wait:
        print(f"DBG wait obstacle dist={nearest_dist:.2f} pt=({nearest_pt[0]:.2f},{nearest_pt[1]:.2f}) wp={_wp_idx}")
        return 0.0, 0.0, False

    # Waypoint reached?
    if dist < 0.35 and _wp_idx < len(_path) - 1:
        _wp_idx += 1
        tx, ty = _path[_wp_idx]
        dx = tx - pose[0]
        dy = ty - pose[1]
        dist = math.hypot(dx, dy)
        target_yaw = math.atan2(dy, dx)
        e = math.atan2(math.sin(target_yaw - pose[2]), math.cos(target_yaw - pose[2]))

    # Tracking law (as specified)
    if abs(e) > 0.35:
        v = 0.0
        w = max(-0.4, min(0.4, 1.5 * e))
    else:
        v = min(0.3, 0.5 * dist + 0.1)
        w = max(-0.4, min(0.4, 1.5 * e))

    print(f"DBG t={t:.2f} pose=({pose[0]:.2f},{pose[1]:.2f},{pose[2]:.2f}) wp={_wp_idx} dist={dist:.2f} e={e:.2f} wait={wait} v={v:.2f} w={w:.2f}")
    return v, w, False

# ========================= [END EDIT REGION] ===============================
```