```python
# [EDIT REGION] mission controller - modify ONLY this block
# ===========================================================================

import math
import numpy as np
import heapq
from collections import deque

# Global state
_path = None          # static path waypoints
_wp_idx = 0           # index in static path
_reverse_mode = False # backing away from close dynamic obstacle
_reverse_start_t = 0.0
_avoid_mode = False   # waiting after reverse
_avoid_start_t = 0.0

def wrap_angle(a):
    return math.atan2(math.sin(a), math.cos(a))

def compute_path():
    """A* on a coarse grid, requiring a modest clearance."""
    margin = 0.5          # keep inside walls
    res = 0.3             # grid resolution (m)
    wx0, wx1, wy0, wy1 = WALLS
    x_min, x_max = wx0 + margin, wx1 - margin
    y_min, y_max = wy0 + margin, wy1 - margin
    nx = int((x_max - x_min) / res) + 1
    ny = int((y_max - y_min) / res) + 1

    def idx_to_world(ix, iy):
        return (x_min + ix * res, y_min + iy * res)

    sx, sy, _ = START
    gx, gy, _ = GOAL
    sx_i = int((sx - x_min) / res)
    sy_i = int((sy - y_min) / res)
    gx_i = int((gx - x_min) / res)
    gy_i = int((gy - y_min) / res)

    # clearance for every cell
    clearance_grid = np.full((nx, ny), -1.0)
    for ix in range(nx):
        for iy in range(ny):
            x, y = idx_to_world(ix, iy)
            clearance_grid[ix, iy] = map_clearance(x, y)

    # require at least 1.0 m clearance (same as the verified safe distance)
    traversable = clearance_grid >= 1.0
    # force start and goal cells to be traversable even if clearance is slightly lower
    if 0 <= sx_i < nx and 0 <= sy_i < ny:
        traversable[sx_i, sy_i] = True
    if 0 <= gx_i < nx and 0 <= gy_i < ny:
        traversable[gx_i, gy_i] = True

    open_set = []
    heapq.heappush(open_set, (0.0, (sx_i, sy_i)))
    came_from = {}
    g_score = {(sx_i, sy_i): 0.0}

    def heuristic(ix, iy):
        x, y = idx_to_world(ix, iy)
        return math.hypot(gx - x, gy - y)

    while open_set:
        _, current = heapq.heappop(open_set)
        if current == (gx_i, gy_i):
            break
        cx, cy = current
        for dx, dy in [(-1,0),(1,0),(0,-1),(0,1),(-1,-1),(1,1),(-1,1),(1,-1)]:
            nx_i, ny_i = cx + dx, cy + dy
            if 0 <= nx_i < nx and 0 <= ny_i < ny and traversable[nx_i, ny_i]:
                tentative_g = g_score[current] + math.hypot(dx * res, dy * res)
                neighbor = (nx_i, ny_i)
                if tentative_g < g_score.get(neighbor, 1e9):
                    came_from[neighbor] = current
                    g_score[neighbor] = tentative_g
                    f = tentative_g + heuristic(nx_i, ny_i)
                    heapq.heappush(open_set, (f, neighbor))

    # reconstruct path
    cur = (gx_i, gy_i)
    if cur not in came_from:
        return []                     # no path found
    cells = []
    while cur != (sx_i, sy_i):
        cells.append(cur)
        cur = came_from[cur]
    cells.append((sx_i, sy_i))
    cells.reverse()
    pts = [idx_to_world(ix, iy) for (ix, iy) in cells]
    pts.append((gx, gy))               # exact goal
    return pts

def get_dynamic_points(pose):
    """Return world‑coordinates of points that belong to moving objects."""
    pts = []
    for which in ["front", "back"]:
        p = lidar2d_points(which)
        if p.size:
            pts.append(p)
    if pts:
        pts2d = np.concatenate(pts, axis=0)
    else:
        pts2d = np.zeros((0, 2))

    pts3d = lidar3d_points()
    if pts3d.size:
        mask = (pts3d[:, 2] > 0.1) & (pts3d[:, 2] < 2.0)
        pts3d = pts3d[mask][:, :2]
        pts = np.concatenate([pts2d, pts3d], axis=0) if pts2d.size else pts3d
    else:
        pts = pts2d

    if pts.size == 0:
        return []
    world = to_world(pts, pose)
    dyn = unmapped_points(world, margin=0.2)
    return dyn.tolist()

def controller(t, pose, env):
    global _path, _wp_idx, _reverse_mode, _reverse_start_t, _avoid_mode, _avoid_start_t
    if _path is None:
        _path = compute_path()
        _wp_idx = 0
        print("DBG path points", len(_path))
        if not _path:                     # no viable static path → give up
            return 0.0, 0.0, True

    x, y, yaw = pose
    dyn_pts = get_dynamic_points(pose)
    nearest_dyn = 1e9
    if dyn_pts:
        nearest_dyn = min(math.hypot(px - x, py - y) for (px, py) in dyn_pts)

    safe_dist = 0.6

    # ---------- 1) Reverse away from a too‑close dynamic obstacle ----------
    if nearest_dyn < safe_dist and not _reverse_mode and not _avoid_mode:
        _reverse_mode = True
        _reverse_start_t = t

    if _reverse_mode:
        if t - _reverse_start_t < 1.0:          # back up slowly for 1 s
            v, w = -0.2, 0.0
            state = "REVERSE"
            print(f"DBG t={t:.2f} rev={_reverse_mode} avoid={_avoid_mode} dyn={nearest_dyn:.2f} cmd=({v:.2f},{w:.2f})")
            return v, w, False
        else:
            _reverse_mode = False
            _avoid_mode = True
            _avoid_start_t = t

    # ---------- 2) Wait for the obstacle to clear ----------
    if _avoid_mode:
        if nearest_dyn > safe_dist + 0.3 and (t - _avoid_start_t) >= 2.0:
            _avoid_mode = False                     # safe to resume
        else:
            v, w = 0.0, 0.0
            state = "AVOID_WAIT"
            print(f"DBG t={t:.2f} rev={_reverse_mode} avoid={_avoid_mode} dyn={nearest_dyn:.2f} cmd=(0.00,0.00)")
            return v, w, False

    # ---------- 3) Normal path following ----------
    tx, ty = _path[_wp_idx]
    dx, dy = tx - x, ty - y
    dist = math.hypot(dx, dy)
    target_angle = math.atan2(dy, dx)
    e = wrap_angle(target_angle - yaw)

    # advance waypoint if close enough
    if _wp_idx < len(_path) - 1 and dist < 0.35:
        _wp_idx += 1
        tx, ty = _path[_wp_idx]
        dx, dy = tx - x, ty - y
        dist = math.hypot(dx, dy)
        target_angle = math.atan2(dy, dx)
        e = wrap_angle(target_angle - yaw)

    # final goal alignment
    if _wp_idx == len(_path) - 1:
        goal_yaw = GOAL[2]
        e_align = wrap_angle(goal_yaw - yaw)
        if abs(e_align) < 0.05:
            print(f"DBG DONE t={t:.2f} pose=({x:.2f},{y:.2f},{yaw:.2f})")
            return 0.0, 0.0, True
        v = 0.0
        w = max(-0.6, min(0.6, 1.5 * e_align))
        state = "ALIGN"
    else:
        if abs(e) > 0.35:
            v = 0.0
            w = max(-0.8, min(0.8, 1.5 * e))
        else:
            v = min(0.6, 0.5 * dist + 0.1)
            w = max(-0.8, min(0.8, 1.5 * e))
        state = "TRACK"

    print(f"DBG t={t:.2f} rev={_reverse_mode} avoid={_avoid_mode} state={state} dyn={nearest_dyn:.2f} cmd=({v:.2f},{w:.2f})")
    return v, w, False

# ========================= [END EDIT REGION] ===============================
```