```python
# [EDIT REGION] mission controller - modify ONLY this block
# ===========================================================================

import numpy as np
import heapq

# ---------- helper utilities ----------
def wrap_angle(a):
    """Wrap angle to [-pi, pi]."""
    return math.atan2(math.sin(a), math.cos(a))

def heuristic(a, b):
    """Euclidean distance heuristic for A*."""
    return math.hypot(b[0] - a[0], b[1] - a[1])

def a_star(start, goal, clearance_req=0.7, res=0.2):
    """Simple 8‑connected A* on a uniform grid.
    Returns a list of (x, y) waypoints from start to goal (including both)."""
    wx0, wx1, wy0, wy1 = WALLS
    # grid limits with a small margin
    min_x = wx0 + res
    max_x = wx1 - res
    min_y = wy0 + res
    max_y = wy1 - res

    # convert world to grid indices
    def to_idx(p):
        ix = int(round((p[0] - min_x) / res))
        iy = int(round((p[1] - min_y) / res))
        return ix, iy

    def to_world(ix, iy):
        return (min_x + ix * res, min_y + iy * res)

    start_idx = to_idx(start)
    goal_idx = to_idx(goal)

    # pre‑compute free cells (cache clearance)
    free = {}
    def is_free(ix, iy):
        key = (ix, iy)
        if key in free:
            return free[key]
        x, y = to_world(ix, iy)
        free[key] = map_clearance(x, y) >= clearance_req
        return free[key]

    # A* structures
    open_set = []
    heapq.heappush(open_set, (0 + heuristic(start, goal), 0, start_idx, None))
    came_from = {}
    g_score = {start_idx: 0}
    closed = set()

    # 8‑connected moves (dx, dy, cost)
    moves = [(-1, 0, res), (1, 0, res), (0, -1, res), (0, 1, res),
             (-1, -1, res * math.sqrt(2)), (1, -1, res * math.sqrt(2)),
             (-1, 1, res * math.sqrt(2)), (1, 1, res * math.sqrt(2))]

    while open_set:
        _, cur_g, cur, parent = heapq.heappop(open_set)
        if cur in closed:
            continue
        came_from[cur] = parent
        if cur == goal_idx:
            break
        closed.add(cur)
        for dx, dy, cost in moves:
            nb = (cur[0] + dx, cur[1] + dy)
            if nb[0] < 0 or nb[1] < 0:
                continue
            # world bounds check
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

    # reconstruct path
    if goal_idx not in came_from:
        return []  # failure
    path = []
    cur = goal_idx
    while cur is not None:
        path.append(to_world(*cur))
        cur = came_from[cur]
    path.reverse()
    return path

# ---------- global state ----------
_STATE = {
    "path": None,          # list of (x, y) waypoints
    "wp_idx": 0,           # current waypoint index
    "mode": "normal",      # "normal" or "avoid"
    "avoid_dir": 1.0,      # direction to rotate while avoiding (rad/s)
}

# ---------- main controller ----------
def controller(t, pose, env):
    """Path‑following controller with simple dynamic‑obstacle avoidance."""
    x, y, yaw = pose

    # --- one‑time path planning ---
    if _STATE["path"] is None:
        raw_path = a_star((x, y), (GOAL[0], GOAL[1]), clearance_req=0.8, res=0.25)
        if not raw_path:
            # no feasible path – give up
            print("DBG", f"{t:.2f}s NO_PATH")
            return 0.0, 0.0, True
        # insert start (exact pose) and goal (exact) to guarantee endpoints
        raw_path[0] = (x, y)
        raw_path[-1] = (GOAL[0], GOAL[1])
        _STATE["path"] = raw_path
        _STATE["wp_idx"] = 1  # first target is the second point
        print("DBG", f"{t:.2f}s PATH_LEN {len(raw_path)}")

    # --- sense dynamic obstacles ---
    pts_front = lidar2d_points("front")
    pts_back = lidar2d_points("back")
    pts = np.vstack([pts_front, pts_back]) if pts_front.size and pts_back.size else pts_front if pts_front.size else pts_back
    world_pts = to_world(pts, pose) if pts.size else np.zeros((0, 2))
    dyn_pts = unmapped_points(world_pts, margin=0.05)

    # distance to nearest dynamic point
    if dyn_pts.shape[0]:
        dists = np.hypot(dyn_pts[:, 0] - x, dyn_pts[:, 1] - y)
        min_dyn_dist = float(dists.min())
    else:
        min_dyn_dist = float('inf')

    # --- avoidance logic ---
    if _STATE["mode"] == "avoid":
        if min_dyn_dist > 0.8:          # clear enough, resume normal driving
            _STATE["mode"] = "normal"
            print("DBG", f"{t:.2f}s AVOID_END min_dyn={min_dyn_dist:.2f}")
        else:
            # keep rotating in place
            v, w = 0.0, _STATE["avoid_dir"] * 0.6
            print("DBG", f"{t:.2f}s AVOIDING min_dyn={min_dyn_dist:.2f} cmd=({v:.2f},{w:.2f})")
            return v, w, False

    elif min_dyn_dist < 0.6:            # obstacle too close → enter avoid mode
        _STATE["mode"] = "avoid"
        # decide a rotation direction (away from the obstacle)
        # simple heuristic: turn opposite to the angle of the closest point
        dx = dyn_pts[np.argmin(dists), 0] - x
        dy = dyn_pts[np.argmin(dists), 1] - y
        angle_to_obs = math.atan2(dy, dx)
        rel = wrap_angle(angle_to_obs - yaw)
        _STATE["avoid_dir"] = -1.0 if rel > 0 else 1.0
        print("DBG", f"{t:.2f}s AVOID_START min_dyn={min_dyn_dist:.2f} dir={_STATE['avoid_dir']:.1f}")
        v, w = 0.0, _STATE["avoid_dir"] * 0.6
        return v, w, False

    # --- normal path following (same law as verified) ---
    path = _STATE["path"]
    idx = _STATE["wp_idx"]
    # if we have reached the current waypoint, advance
    while idx < len(path):
        tx, ty = path[idx]
        dist = math.hypot(tx - x, ty - y)
        if dist < 0.35:
            idx += 1
        else:
            break
    _STATE["wp_idx"] = idx

    # final goal handling
    if idx >= len(path):
        # alignment phase
        e = wrap_angle(GOAL[2] - yaw)
        w = max(-0.6, min(0.6, 1.5 * e))
        v = 0.0
        done = abs(e) < 0.05
        print("DBG", f"{t:.2f}s ALIGN e={e:.2f} cmd=({v:.2f},{w:.2f}) done={done}")
        return v, w, done

    # otherwise move toward current waypoint
    tx, ty = path[idx]
    e = wrap_angle(math.atan2(ty - y, tx - x) - yaw)
    dist = math.hypot(tx - x, ty - y)

    if abs(e) > 0.35:
        v = 0.0
        w = max(-0.8, min(0.8, 1.5 * e))
    else:
        v = min(0.6, 0.5 * dist + 0.1)
        w = max(-0.8, min(0.8, 1.5 * e))

    print("DBG", f"{t:.2f}s MOVE wp={idx}/{len(path)-1} dist={dist:.2f} e={e:.2f} dyn={min_dyn_dist:.2f} cmd=({v:.2f},{w:.2f})")
    return v, w, False


# ========================= [END EDIT REGION] ===============================
```