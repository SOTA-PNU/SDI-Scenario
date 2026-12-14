```python
# [EDIT REGION] mission controller - modify ONLY this block
# ===========================================================================

import math
import numpy as np
import heapq
from collections import deque

def wrap_angle(a):
    return math.atan2(math.sin(a), math.cos(a))

def clamp(val, lo, hi):
    return max(lo, min(hi, val))

_path = None
_wp_idx = 0
_last_unsafe = -1.0
_unsafe_counter = 0

# ---------- perimeter path (left wall → top → goal) ----------
def compute_path(start, goal):
    margin = 0.9
    wx0, wx1, wy0, wy1 = WALLS
    # points: start → up left wall → across top → goal
    p1 = (start[0], start[1])
    p2 = (start[0], wy1 - margin)          # up near north wall
    p3 = (goal[0], wy1 - margin)           # across top at goal's x
    p4 = (goal[0], goal[1])                # final goal
    segs = [(p1, p2), (p2, p3), (p3, p4)]
    for a, b in segs:
        if segment_clearance(a, b) < margin:
            # fallback to grid A* if any segment too tight
            return a_star_path(start, goal, margin)
    return [p1, p2, p3, p4]

def a_star_path(start, goal, margin):
    res = 0.5
    wx0, wx1, wy0, wy1 = WALLS
    xs = np.arange(wx0 + margin, wx1 - margin + 1e-3, res)
    ys = np.arange(wy0 + margin, wy1 - margin + 1e-3, res)
    def idx_to_pt(i, j):
        return xs[i], ys[j]
    safe = set()
    for i, x in enumerate(xs):
        for j, y in enumerate(ys):
            if map_clearance(x, y) >= margin:
                safe.add((i, j))
    def pt_to_idx(p):
        ix = int(round((p[0] - xs[0]) / res))
        iy = int(round((p[1] - ys[0]) / res))
        ix = max(0, min(len(xs) - 1, ix))
        iy = max(0, min(len(ys) - 1, iy))
        return ix, iy
    start_idx = pt_to_idx(start)
    goal_idx = pt_to_idx(goal)
    open_set = []
    heapq.heappush(open_set, (0.0, start_idx))
    came_from = {}
    g_score = {start_idx: 0.0}
    def heuristic(a, b):
        ax, ay = idx_to_pt(*a)
        bx, by = idx_to_pt(*b)
        return math.hypot(ax - bx, ay - by)
    while open_set:
        _, current = heapq.heappop(open_set)
        if current == goal_idx:
            path = []
            cur = current
            while cur != start_idx:
                path.append(idx_to_pt(*cur))
                cur = came_from[cur]
            path.append(idx_to_pt(*start_idx))
            path.reverse()
            return path
        cx, cy = current
        for dx in (-1, 0, 1):
            for dy in (-1, 0, 1):
                if dx == 0 and dy == 0:
                    continue
                nx, ny = cx + dx, cy + dy
                if (nx, ny) not in safe:
                    continue
                p = idx_to_pt(cx, cy)
                q = idx_to_pt(nx, ny)
                if segment_clearance(p, q) < margin:
                    continue
                tentative_g = g_score[current] + math.hypot(dx, dy) * res
                if (nx, ny) not in g_score or tentative_g < g_score[(nx, ny)]:
                    came_from[(nx, ny)] = current
                    g_score[(nx, ny)] = tentative_g
                    f = tentative_g + heuristic((nx, ny), goal_idx)
                    heapq.heappush(open_set, (f, (nx, ny)))
    return None

# ---------- sensor processing ----------
def get_dynamic_obstacle(pose):
    pts = np.vstack([lidar2d_points('front'), lidar2d_points('back')])
    if pts.size == 0:
        return None, None
    world = to_world(pts, pose)
    unmapped = unmapped_points(world, margin=0.1)
    if unmapped.shape[0] == 0:
        return None, None
    dx = unmapped[:, 0] - pose[0]
    dy = unmapped[:, 1] - pose[1]
    dists = np.hypot(dx, dy)
    mask = dists < 2.0
    if not np.any(mask):
        return None, None
    dists = dists[mask]
    dx = dx[mask]
    dy = dy[mask]
    idx = int(np.argmin(dists))
    return float(dists[idx]), wrap_angle(math.atan2(dy[idx], dx[idx]) - pose[2])

# ---------- controller ----------
def controller(t, pose, env):
    global _path, _wp_idx, _last_unsafe, _unsafe_counter
    if _path is None:
        _path = compute_path((START[0], START[1]), (GOAL[0], GOAL[1]))
        if _path is None:
            print("DBG", f"No path found at t={t:.2f}s")
            return 0.0, 0.0, False
        _wp_idx = 1
        min_clear = min(segment_clearance(p, q) for p, q in zip(_path, _path[1:]))
        print("DBG", f"Path pts={len(_path)} min_clear={min_clear:.2f}")

    dyn_dist, dyn_angle = get_dynamic_obstacle(pose)
    # stop if any unmapped point within 1.2 m
    if dyn_dist is not None and dyn_dist < 1.2:
        _last_unsafe = t
        _unsafe_counter += 1
        print("DBG", f"Stop for dyn obs dist={dyn_dist:.2f} ang={dyn_angle:.2f} cnt={_unsafe_counter}")
        if _unsafe_counter >= 5:
            if _wp_idx < len(_path) - 1:
                _wp_idx += 1
                print("DBG", f"Skipping waypoint, new idx={_wp_idx}")
            _unsafe_counter = 0
        return 0.0, 0.0, False
    else:
        _unsafe_counter = 0
    if t - _last_unsafe < 0.3:
        print("DBG", f"Brief wait after obstacle dt={t - _last_unsafe:.2f}s")
        return 0.0, 0.0, False

    if _wp_idx >= len(_path):
        e = wrap_angle(GOAL[2] - pose[2])
        w = clamp(1.5 * e, -0.6, 0.6)
        v = 0.0
        aligned = abs(e) < 0.05
        print("DBG", f"Align e={e:.2f} aligned={aligned}")
        return v, w, aligned

    tx, ty = _path[_wp_idx]
    dx = tx - pose[0]
    dy = ty - pose[1]
    dist = math.hypot(dx, dy)
    e = wrap_angle(math.atan2(dy, dx) - pose[2])
    if dist < 0.35 and _wp_idx < len(_path) - 1:
        _wp_idx += 1
        tx, ty = _path[_wp_idx]
        dx = tx - pose[0]
        dy = ty - pose[1]
        dist = math.hypot(dx, dy)
        e = wrap_angle(math.atan2(dy, dx) - pose[2])
    if abs(e) > 0.35:
        v = 0.0
        w = clamp(1.5 * e, -0.8, 0.8)
    else:
        v = min(0.6, 0.5 * dist + 0.1)
        w = clamp(1.5 * e, -0.8, 0.8)
    print("DBG", f"t={t:.2f} wp={_wp_idx} pos=({pose[0]:.2f},{pose[1]:.2f}) e={e:.2f} d={dist:.2f} v={v:.2f} w={w:.2f}")
    return v, w, False

# ========================= [END EDIT REGION] ===============================
```