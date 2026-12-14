Let's modify code accordingly.
```python
# [EDIT REGION] mission controller - modify ONLY this block
# ===========================================================================

import numpy as np
import heapq

def wrap_angle(a):
    return math.atan2(math.sin(a), math.cos(a))

def heuristic(a, b):
    return math.hypot(b[0] - a[0], b[1] - a[1])

def a_star(start, goal, clearance_req=0.8, res=0.25):
    wx0, wx1, wy0, wy1 = WALLS
    min_x, min_y = wx0 + res, wy0 + res
    def to_idx(p):
        return int(round((p[0] - min_x) / res)), int(round((p[1] - min_y) / res))
    def to_world(ix, iy):
        return (min_x + ix * res, min_y + iy * res)
    start_idx = to_idx(start)
    goal_idx = to_idx(goal)
    free = {}
    def is_free(ix, iy):
        key = (ix, iy)
        if key in free:
            return free[key]
        x, y = to_world(ix, iy)
        free[key] = map_clearance(x, y) >= clearance_req
        return free[key]
    open_set = []
    heapq.heappush(open_set, (heuristic(start, goal), 0, start_idx, None))
    came_from = {}
    g_score = {start_idx: 0}
    closed = set()
    moves = [(-1,0,res),(1,0,res),(0,-1,res),(0,1,res),
             (-1,-1,res*math.sqrt(2)),(1,-1,res*math.sqrt(2)),
             (-1,1,res*math.sqrt(2)),(1,1,res*math.sqrt(2))]
    while open_set:
        _, cur_g, cur, parent = heapq.heappop(open_set)
        if cur in closed:
            continue
        came_from[cur] = parent
        if cur == goal_idx:
            break
        closed.add(cur)
        for dx, dy, cost in moves:
            nb = (cur[0]+dx, cur[1]+dy)
            wx, wy = to_world(*nb)
            if not (wx0 <= wx <= wx1 and wy0 <= wy <= wy1):
                continue
            if not is_free(*nb):
                continue
            tentative_g = cur_g + cost
            if nb in g_score and tentative_g >= g_score[nb]:
                continue
            g_score[nb] = tentative_g
            f = tentative_g + heuristic((wx, wy), goal)
            heapq.heappush(open_set, (f, tentative_g, nb, cur))
    if goal_idx not in came_from:
        return []
    path = []
    cur = goal_idx
    while cur is not None:
        path.append(to_world(*cur))
        cur = came_from[cur]
    path.reverse()
    return path

# global state
_STATE = {
    "path": None,
    "wp_idx": 0,
    "safe_counter": 0,   # counts consecutive safe steps
}

def controller(t, pose, env):
    x, y, yaw = pose

    # one‑time planning
    if _STATE["path"] is None:
        raw = a_star((x, y), (GOAL[0], GOAL[1]), clearance_req=0.8, res=0.25)
        if not raw:
            print("DBG", f"{t:.2f}s NO_PATH")
            return 0.0, 0.0, True
        raw[0] = (x, y)
        raw[-1] = (GOAL[0], GOAL[1])
        _STATE["path"] = raw
        _STATE["wp_idx"] = 1
        print("DBG", f"{t:.2f}s PATH_LEN {len(raw)}")

    # sensor fusion
    pts_f = lidar2d_points("front")
    pts_b = lidar2d_points("back")
    if pts_f.size and pts_b.size:
        pts = np.vstack([pts_f, pts_b])
    else:
        pts = pts_f if pts_f.size else pts_b
    world_pts = to_world(pts, pose) if pts.size else np.zeros((0, 2))
    dyn_pts = unmapped_points(world_pts, margin=0.05)
    if dyn_pts.shape[0]:
        dists = np.hypot(dyn_pts[:,0]-x, dyn_pts[:,1]-y)
        min_dyn = float(dists.min())
    else:
        min_dyn = float('inf')

    # safety stop: require a clear distance of 1.5 m for at least 0.5 s before moving
    if min_dyn < 1.5:
        _STATE["safe_counter"] = 0
        print("DBG", f"{t:.2f}s STOP min_dyn={min_dyn:.2f}")
        return 0.0, 0.0, False
    else:
        _STATE["safe_counter"] += 1
        if _STATE["safe_counter"] < 30:   # 30 steps ≈ 0.5 s at 60 Hz
            print("DBG", f"{t:.2f}s WAIT_SAFE cnt={_STATE['safe_counter']}")
            return 0.0, 0.0, False

    # normal path following (verified law)
    path = _STATE["path"]
    idx = _STATE["wp_idx"]
    while idx < len(path):
        tx, ty = path[idx]
        if math.hypot(tx - x, ty - y) < 0.35:
            idx += 1
        else:
            break
    _STATE["wp_idx"] = idx

    if idx >= len(path):
        e = wrap_angle(GOAL[2] - yaw)
        w = max(-0.6, min(0.6, 1.5 * e))
        v = 0.0
        done = abs(e) < 0.05
        print("DBG", f"{t:.2f}s ALIGN e={e:.2f} cmd=({v:.2f},{w:.2f}) done={done}")
        return v, w, done

    tx, ty = path[idx]
    e = wrap_angle(math.atan2(ty - y, tx - x) - yaw)
    dist = math.hypot(tx - x, ty - y)
    if abs(e) > 0.35:
        v, w = 0.0, max(-0.8, min(0.8, 1.5 * e))
    else:
        v = min(0.6, 0.5 * dist + 0.1)   # original forward law
        w = max(-0.8, min(0.8, 1.5 * e))
    print("DBG", f"{t:.2f}s MOVE wp={idx}/{len(path)-1} dist={dist:.2f} e={e:.2f} dyn={min_dyn:.2f} cmd=({v:.2f},{w:.2f})")
    return v, w, False

# ========================= [END EDIT REGION] ===============================
```