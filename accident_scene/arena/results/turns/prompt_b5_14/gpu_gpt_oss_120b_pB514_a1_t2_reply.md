We'll produce updated code block.
```python
# [EDIT REGION] mission controller - modify ONLY this block
# ===========================================================================

# Global state
_PATH = []          # static waypoints computed once
_WP_IDX = 0
_RES = 0.2
_SAFE_MARGIN = 0.5   # required clearance from static obstacles (m)

def _plan_path():
    """A* on a coarse grid to obtain a collision‑free waypoint list."""
    global _PATH, _WP_IDX
    wx0, wx1, wy0, wy1 = WALLS
    nx = int((wx1 - wx0) / _RES) + 1
    ny = int((wy1 - wy0) / _RES) + 1

    def idx_to_world(ix, iy):
        return wx0 + ix * _RES, wy0 + iy * _RES

    sx, sy = int((START[0] - wx0) / _RES), int((START[1] - wy0) / _RES)
    gx, gy = int((GOAL[0] - wx0) / _RES), int((GOAL[1] - wy0) / _RES)

    # cells that are individually safe
    traversable = [[False] * ny for _ in range(nx)]
    for ix in range(nx):
        for iy in range(ny):
            x, y = idx_to_world(ix, iy)
            if map_clearance(x, y) >= _SAFE_MARGIN:
                traversable[ix][iy] = True

    open_set = []
    heapq.heappush(open_set, (0.0, (sx, sy)))
    came_from = {}
    g_score = {(sx, sy): 0.0}

    def heuristic(ix, iy):
        x, y = idx_to_world(ix, iy)
        return math.hypot(x - GOAL[0], y - GOAL[1])

    moves = [(1,0),(-1,0),(0,1),(0,-1),(1,1),(1,-1),(-1,1),(-1,-1)]

    while open_set:
        _, cur = heapq.heappop(open_set)
        if cur == (gx, gy):
            break
        cx, cy = cur
        for dx, dy in moves:
            nx_i, ny_i = cx + dx, cy + dy
            if not (0 <= nx_i < nx and 0 <= ny_i < ny):
                continue
            if not traversable[nx_i][ny_i]:
                continue
            p = idx_to_world(cx, cy)
            q = idx_to_world(nx_i, ny_i)
            if segment_clearance(p, q) < _SAFE_MARGIN:
                continue
            tentative = g_score[cur] + math.hypot(dx, dy) * _RES
            if (nx_i, ny_i) not in g_score or tentative < g_score[(nx_i, ny_i)]:
                g_score[(nx_i, ny_i)] = tentative
                f = tentative + heuristic(nx_i, ny_i)
                heapq.heappush(open_set, (f, (nx_i, ny_i)))
                came_from[(nx_i, ny_i)] = cur
    else:
        print("DBG [plan] no path found")
        _PATH = []
        _WP_IDX = 0
        return

    # reconstruct path
    cells = []
    cur = (gx, gy)
    while cur != (sx, sy):
        cells.append(cur)
        cur = came_from[cur]
    cells.append((sx, sy))
    cells.reverse()
    pts = [idx_to_world(ix, iy) for ix, iy in cells]

    # simple collinear pruning
    pruned = []
    for pt in pts:
        if len(pruned) < 2:
            pruned.append(pt)
            continue
        x1, y1 = pruned[-2]
        x2, y2 = pruned[-1]
        x3, y3 = pt
        if abs((x2 - x1)*(y3 - y1) - (y2 - y1)*(x3 - x1)) < 1e-3:
            pruned[-1] = (x3, y3)
        else:
            pruned.append(pt)

    _PATH = pruned
    _WP_IDX = 1
    min_seg = min(segment_clearance(_PATH[i], _PATH[i+1]) for i in range(len(_PATH)-1)) \
              if len(_PATH) > 1 else float('inf')
    print(f"DBG [plan] waypoints={len(_PATH)} min_seg_clear={min_seg:.2f}")

def _wrap_angle(a):
    return math.atan2(math.sin(a), math.cos(a))

def _pure_pursuit(pose, target, final=False):
    """Pure‑pursuit controller from the prompt."""
    x, y, yaw = pose
    tx, ty = target
    dist = math.hypot(tx - x, ty - y)
    e = _wrap_angle(math.atan2(ty - y, tx - x) - yaw)

    if final:
        if dist < 0.25:
            e = _wrap_angle(GOAL[2] - yaw)
            w = max(-0.4, min(0.4, 1.5 * e))
            if abs(e) < 0.05:
                return 0.0, 0.0, True
            return 0.0, w, False

    if abs(e) > 0.35:
        v = 0.0
        w = max(-0.4, min(0.4, 1.5 * e))
    else:
        v = min(0.3, 0.5 * dist + 0.1)
        w = max(-0.4, min(0.4, 1.5 * e))
    return v, w, False

def controller(t, pose, env):
    """Main controller called at 60 Hz."""
    global _PATH, _WP_IDX

    # compute static path once
    if not _PATH:
        _plan_path()
        if not _PATH:
            return 0.0, 0.0, False

    # advance to next waypoint when close enough
    if _WP_IDX < len(_PATH):
        wx, wy = _PATH[_WP_IDX]
        if math.hypot(wx - pose[0], wy - pose[1]) < 0.35:
            _WP_IDX += 1

    # finished all waypoints → final alignment at GOAL
    if _WP_IDX >= len(_PATH):
        v, w, done = _pure_pursuit(pose, (GOAL[0], GOAL[1]), final=True)
        return v, w, done

    target = _PATH[_WP_IDX]

    # base command from pure‑pursuit
    base_v, base_w, _ = _pure_pursuit(pose, target)

    # candidate commands (including slower, stop, in‑place turn, back‑up)
    candidates = [
        (base_v, base_w),
        (max(0.0, base_v * 0.5), base_w),   # slower forward
        (0.0, 0.0),                         # wait
        (0.0, 0.4),                         # turn left in place
        (0.0, -0.4),                        # turn right in place
        (-0.2, 0.0)                         # back up a little
    ]

    # evaluate candidates with check_motion (short horizon, safe margin)
    best_cmd = (0.0, 0.0)
    best_progress = float('inf')
    longest_safe = -1.0

    for v, w in candidates:
        try:
            res = check_motion(v, w, horizon_s=2.0, dt=0.1, margin_m=0.2)
        except Exception:
            continue

        if res["t_hit"] is None:
            # safe for the whole horizon – see how close we get to the target
            ex, ey, _ = res["end_pose"]
            d = math.hypot(ex - target[0], ey - target[1])
            if d < best_progress:
                best_progress = d
                best_cmd = (v, w)
        else:
            # keep the command that delays collision the longest
            if res["t_hit"] > longest_safe:
                longest_safe = res["t_hit"]
                best_cmd = (v, w)

    hit_info = res["t_hit"] if "res" in locals() else None
    print(f"DBG t={t:.2f} wp={_WP_IDX}/{len(_PATH)} cmd=({best_cmd[0]:.2f},{best_cmd[1]:.2f}) hit={hit_info}")
    return best_cmd[0], best_cmd[1], False

# ========================= [END EDIT REGION] ===============================
```