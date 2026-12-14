```python
# [EDIT REGION] mission controller - modify ONLY this block
# ===========================================================================

# Global variables for path planning
_PATH = None          # List of (x, y) waypoints from START to GOAL
_PATH_IDX = 0         # Current target waypoint index
_SAFE_MARGIN = 0.6    # Minimum clearance from any map object (m)
_RESOLUTION = 0.5      # Grid resolution for A* (m)

def _wrap_angle(a):
    return math.atan2(math.sin(a), math.cos(a))

def _clamp(v, lo, hi):
    return max(lo, min(hi, v))

def _grid_coords(x, y):
    # Convert world coordinates to grid indices
    wx0, wx1, wy0, wy1 = WALLS
    ix = int((x - wx0) // _RESOLUTION)
    iy = int((y - wy0) // _RESOLUTION)
    return ix, iy

def _world_from_grid(ix, iy):
    wx0, _, wy0, _ = WALLS
    x = wx0 + (ix + 0.5) * _RESOLUTION
    y = wy0 + (iy + 0.5) * _RESOLUTION
    return x, y

def _neighbors(ix, iy, max_ix, max_iy):
    for dx in (-1, 0, 1):
        for dy in (-1, 0, 1):
            if dx == 0 and dy == 0:
                continue
            nx, ny = ix + dx, iy + dy
            if 0 <= nx <= max_ix and 0 <= ny <= max_iy:
                yield nx, ny, math.hypot(dx, dy) * _RESOLUTION

def _plan_path():
    global _PATH, _PATH_IDX
    # A* on a uniform grid, using segment_clearance to verify edges
    wx0, wx1, wy0, wy1 = WALLS
    max_ix = int((wx1 - wx0) / _RESOLUTION) - 1
    max_iy = int((wy1 - wy0) / _RESOLUTION) - 1
    start_ix, start_iy = _grid_coords(START[0], START[1])
    goal_ix, goal_iy = _grid_coords(GOAL[0], GOAL[1])

    # Pre‑compute which cells are free (center clearance >= margin)
    free = [[False] * (max_iy + 1) for _ in range(max_ix + 1)]
    for ix in range(max_ix + 1):
        for iy in range(max_iy + 1):
            x, y = _world_from_grid(ix, iy)
            if map_clearance(x, y) >= _SAFE_MARGIN:
                free[ix][iy] = True

    start = (start_ix, start_iy)
    goal = (goal_ix, goal_iy)
    if not free[start_ix][start_iy] or not free[goal_ix][goal_iy]:
        print("DBG start or goal not free, cannot plan path")
        return False

    frontier = []
    heapq.heappush(frontier, (0.0, start))
    came_from = {start: None}
    cost_so_far = {start: 0.0}
    while frontier:
        _, current = heapq.heappop(frontier)
        if current == goal:
            break
        cx, cy = current
        for nx, ny, step_cost in _neighbors(cx, cy, max_ix, max_iy):
            if not free[nx][ny]:
                continue
            # verify the straight segment between cell centers is safe
            p = _world_from_grid(cx, cy)
            q = _world_from_grid(nx, ny)
            if segment_clearance(p, q) < _SAFE_MARGIN:
                continue
            new_cost = cost_so_far[current] + step_cost
            nxt = (nx, ny)
            if nxt not in cost_so_far or new_cost < cost_so_far[nxt]:
                cost_so_far[nxt] = new_cost
                # heuristic = Euclidean distance to goal cell center
                gx, gy = _world_from_grid(goal_ix, goal_iy)
                hx, hy = _world_from_grid(nx, ny)
                priority = new_cost + math.hypot(gx - hx, gy - hy)
                heapq.heappush(frontier, (priority, nxt))
                came_from[nxt] = current
    else:
        print("DBG path planning failed: no route found")
        return False

    # reconstruct path
    path = []
    cur = goal
    while cur is not None:
        path.append(_world_from_grid(*cur))
        cur = came_from[cur]
    path.reverse()
    # Insert START and GOAL explicitly to avoid rounding gaps
    if path[0] != (START[0], START[1]):
        path.insert(0, (START[0], START[1]))
    if path[-1] != (GOAL[0], GOAL[1]):
        path.append((GOAL[0], GOAL[1]))
    # verify whole path segments
    min_seg_clear = min(segment_clearance(path[i], path[i+1]) for i in range(len(path)-1))
    print(f"DBG path planned: {len(path)} pts, min_seg_clear={min_seg_clear:.2f}")
    _PATH = path
    _PATH_IDX = 1  # first waypoint after START
    return True

def _next_target(pose):
    global _PATH_IDX
    if _PATH is None:
        return None
    # advance index if we are within pass radius of current waypoint
    while _PATH_IDX < len(_PATH):
        tx, ty = _PATH[_PATH_IDX]
        if math.hypot(pose[0] - tx, pose[1] - ty) < 0.35:
            _PATH_IDX += 1
        else:
            break
    if _PATH_IDX >= len(_PATH):
        return None
    return _PATH[_PATH_IDX]

def controller(t, pose, env):
    """Path planning + pure‑pursuit follow using choose_command()."""
    global _PATH, _PATH_IDX
    # Plan once
    if _PATH is None:
        ok = _plan_path()
        if not ok:
            # fallback: stay still
            return 0.0, 0.0, False

    # Goal handling
    gx, gy, gyaw = GOAL
    dist_to_goal = math.hypot(pose[0] - gx, pose[1] - gy)
    if dist_to_goal < 0.25:
        # alignment phase
        e = _wrap_angle(gyaw - pose[2])
        w = _clamp(1.5 * e, -0.4, 0.4)
        v, w, info = choose_command(0.0, w, (gx, gy))
        # if aligned and command is zero, finish
        if abs(e) < 0.05 and abs(v) < 1e-3 and abs(w) < 1e-3:
            return 0.0, 0.0, True
        return v, w, False

    # Normal follow
    target = _next_target(pose)
    if target is None:
        # no more waypoints, head to goal directly
        target = (gx, gy)
    tx, ty = target
    dx, dy = tx - pose[0], ty - pose[1]
    dist = math.hypot(dx, dy)
    angle_to_target = math.atan2(dy, dx)
    e = _wrap_angle(angle_to_target - pose[2])
    if abs(e) > 0.35:
        v_cmd = 0.0
        w_cmd = _clamp(1.5 * e, -0.4, 0.4)
    else:
        v_cmd = min(0.3, 0.5 * dist + 0.1)
        w_cmd = _clamp(1.5 * e, -0.4, 0.4)
    v, w, info = choose_command(v_cmd, w_cmd, (tx, ty))
    return v, w, False

# ========================= [END EDIT REGION] ===============================
```