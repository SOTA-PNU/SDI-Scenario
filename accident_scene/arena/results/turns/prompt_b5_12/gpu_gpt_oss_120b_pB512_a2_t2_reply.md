```python
# [EDIT REGION] mission controller - modify ONLY this block
# ===========================================================================

# Global state for path planning and execution
_path = None          # List of (x, y) waypoints from START to GOAL (includes START & GOAL)
_wp_idx = 0           # Current waypoint index in _path
_waiting = False      # Whether we are currently waiting for a dynamic obstacle to clear

# Parameters
_RES = 0.2            # Grid resolution for A* (meters) – fine enough for narrow passages
_MIN_CLEAR = 0.6      # Minimum clearance from static map (meters) – ensures robot body safety
_DETECT_DIST = 1.0    # Distance to consider a dynamic obstacle (meters)

# Detect a dynamic (unmapped) point directly ahead of the robot
def _dynamic_obstacle_present(pose):
    pts_front = lidar2d_points('front')
    pts_back = lidar2d_points('back')
    if pts_front.size == 0 and pts_back.size == 0:
        return False
    pts = np.vstack([pts_front, pts_back])
    pts_world = to_world(pts, pose)
    dyn_pts = unmapped_points(pts_world, margin=0.2)
    if dyn_pts.size == 0:
        return False
    x, y, yaw = pose
    c, s = math.cos(-yaw), math.sin(-yaw)  # rotate world -> robot frame
    rel = dyn_pts[:, :2] - np.array([x, y])
    rel_x = c * rel[:, 0] - s * rel[:, 1]
    rel_y = s * rel[:, 0] + c * rel[:, 1]
    ahead = (rel_x > 0) & (np.hypot(rel_x, rel_y) < _DETECT_DIST) & (np.abs(rel_y) < rel_x * math.tan(math.radians(60)))
    return np.any(ahead)

def _plan_path():
    """Compute a collision‑free waypoint list using A* on a fine grid.
    Returns a list of (x, y) points including START and GOAL.
    """
    wx0, wx1, wy0, wy1 = WALLS
    ix_min = int(math.floor(wx0 / _RES))
    iy_min = int(math.floor(wy0 / _RES))
    ix_max = int(math.ceil(wx1 / _RES))
    iy_max = int(math.ceil(wy1 / _RES))

    def world(ix, iy):
        return ix * _RES, iy * _RES

    def cell_clear(ix, iy):
        x, y = world(ix, iy)
        return map_clearance(x, y) >= _MIN_CLEAR

    sx, sy, _ = START
    gx, gy, _ = GOAL
    s_ix, s_iy = int(round(sx / _RES)), int(round(sy / _RES))
    g_ix, g_iy = int(round(gx / _RES)), int(round(gy / _RES))

    open_set = []
    heapq.heappush(open_set, (0.0, (s_ix, s_iy)))
    came_from = {}
    g_score = {(s_ix, s_iy): 0.0}

    def heuristic(ix, iy):
        return math.hypot((ix - g_ix) * _RES, (iy - g_iy) * _RES)

    moves = [(1,0), (-1,0), (0,1), (0,-1), (1,1), (1,-1), (-1,1), (-1,-1)]
    while open_set:
        _, current = heapq.heappop(open_set)
        if current == (g_ix, g_iy):
            path = []
            cur = current
            while cur != (s_ix, s_iy):
                path.append(world(*cur))
                cur = came_from[cur]
            path.append(world(s_ix, s_iy))
            path.reverse()
            path[-1] = (gx, gy)
            return path
        cx, cy = current
        for dx, dy in moves:
            nx, ny = cx + dx, cy + dy
            if nx < ix_min or nx > ix_max or ny < iy_min or ny > iy_max:
                continue
            if (nx, ny) != (g_ix, g_iy) and not cell_clear(nx, ny):
                continue
            tentative_g = g_score[current] + math.hypot(dx, dy) * _RES
            if (nx, ny) not in g_score or tentative_g < g_score[(nx, ny)]:
                g_score[(nx, ny)] = tentative_g
                f = tentative_g + heuristic(nx, ny)
                heapq.heappush(open_set, (f, (nx, ny)))
                came_from[(nx, ny)] = current
    return None

def controller(t, pose, env):
    global _path, _wp_idx, _waiting
    # Initial safety pause – wait ~2 minutes before moving
    if t < 120.0:
        if not _waiting:
            print("DBG", f"INIT WAIT start t={t:.2f}")
            _waiting = True
        return 0.0, 0.0, False
    else:
        if _waiting:
            print("DBG", f"INIT WAIT end t={t:.2f}")
            _waiting = False

    if _path is None:
        _path = _plan_path()
        if _path is None:
            print("DBG", "[FAIL] No path found")
            return 0.0, 0.0, True
        _wp_idx = 1 if len(_path) > 1 else 0
        print("DBG", f"[INFO] Path with {len(_path)} waypoints planned")

    # Alignment phase (final orientation at GOAL)
    if _wp_idx >= len(_path):
        tx, ty, tyaw = GOAL
        x, y, yaw = pose
        e = math.atan2(math.sin(tyaw - yaw), math.cos(tyaw - yaw))
        w = max(-0.4, min(0.4, 1.5 * e))
        done = abs(e) < 0.05
        print("DBG", f"ALIGN t={t:.2f} e={e:.3f} w={w:.3f} done={done}")
        return 0.0, w, done

    # Follow the planned waypoints
    tx, ty = _path[_wp_idx]
    x, y, yaw = pose
    dx, dy = tx - x, ty - y
    dist = math.hypot(dx, dy)
    target_angle = math.atan2(dy, dx)
    e = math.atan2(math.sin(target_angle - yaw), math.cos(target_angle - yaw))

    # Reactive waiting for dynamic obstacles ahead
    dyn_present = _dynamic_obstacle_present(pose)
    if dyn_present:
        if not _waiting:
            print("DBG", f"WAIT start t={t:.2f} wp={_wp_idx} dist={dist:.2f}")
        _waiting = True
    else:
        if _waiting:
            print("DBG", f"WAIT end t={t:.2f} wp={_wp_idx} dist={dist:.2f}")
        _waiting = False

    if _waiting:
        print("DBG", f"WAITING t={t:.2f} wp={_wp_idx} dyn={dyn_present}")
        return 0.0, 0.0, False

    # Advance to next waypoint when close enough
    if dist < 0.35 and _wp_idx < len(_path) - 1:
        _wp_idx += 1
        print("DBG", f"ADVANCE wp={_wp_idx} t={t:.2f}")
        tx, ty = _path[_wp_idx]
        dx, dy = tx - x, ty - y
        dist = math.hypot(dx, dy)
        target_angle = math.atan2(dy, dx)
        e = math.atan2(math.sin(target_angle - yaw), math.cos(target_angle - yaw))

    # Follow the reference controller (same as verified safe controller)
    if abs(e) > 0.35:
        v = 0.0
        w = max(-0.4, min(0.4, 1.5 * e))
    else:
        v = min(0.3, 0.5 * dist + 0.1)
        w = max(-0.4, min(0.4, 1.5 * e))

    print("DBG", f"CTRL t={t:.2f} wp={_wp_idx} dist={dist:.2f} e={e:.3f} v={v:.2f} w={w:.2f} dyn={dyn_present}")
    return v, w, False

# ========================= [END EDIT REGION] ===============================
```