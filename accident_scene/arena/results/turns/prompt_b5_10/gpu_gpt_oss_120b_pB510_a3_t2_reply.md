```python
# [EDIT REGION] mission controller - modify ONLY this block
# ===========================================================================

import math
import heapq
import numpy as np

_path = None
_next_wp = 0
_start_wait = None          # time when we started waiting at the start

_GRID_RES = 0.5
_MIN_CLEAR = 0.8
_MAX_SPEED = 0.6
_MAX_ANG = 0.8
_WAIT_TIME = 30.0           # stay still for the first 30 s to let the mover pass

def _plan_path(start, goal):
    wx0, wx1, wy0, wy1 = (-10.3, 9.35, -12.15, 17.95)
    xs = np.arange(wx0, wx1 + _GRID_RES, _GRID_RES)
    ys = np.arange(wy0, wy1 + _GRID_RES, _GRID_RES)

    def idx_to_world(i, j):
        return xs[i], ys[j]

    free = {}
    for i, x in enumerate(xs):
        for j, y in enumerate(ys):
            if map_clearance(x, y) >= _MIN_CLEAR:
                free[(i, j)] = True

    neighbor_offsets = [(-1, -1), (-1, 0), (-1, 1),
                        (0, -1), (0, 1),
                        (1, -1), (1, 0), (1, 1)]

    def world_to_idx(px, py):
        i = int(round((px - wx0) / _GRID_RES))
        j = int(round((py - wy0) / _GRID_RES))
        i = max(0, min(i, len(xs) - 1))
        j = max(0, min(j, len(ys) - 1))
        return i, j

    si, sj = world_to_idx(*start)
    gi, gj = world_to_idx(*goal)

    open_set = []
    heapq.heappush(open_set, (0, (si, sj)))
    came_from = {}
    g_score = {(si, sj): 0}

    def heuristic(i, j):
        gx, gy = idx_to_world(i, j)
        gxg, gig = idx_to_world(gi, gj)
        return math.hypot(gx - gxg, gy - gig)

    while open_set:
        _, current = heapq.heappop(open_set)
        if current == (gi, gj):
            path = []
            cur = current
            while cur in came_from:
                path.append(idx_to_world(*cur))
                cur = came_from[cur]
            path.append(idx_to_world(si, sj))
            path.reverse()
            return path

        for di, dj in neighbor_offsets:
            ni, nj = current[0] + di, current[1] + dj
            if (ni, nj) not in free:
                continue
            p = idx_to_world(*current)
            q = idx_to_world(ni, nj)
            if segment_clearance(p, q) < _MIN_CLEAR:
                continue
            tentative_g = g_score[current] + math.hypot(di, dj) * _GRID_RES
            if (ni, nj) not in g_score or tentative_g < g_score[(ni, nj)]:
                came_from[(ni, nj)] = current
                g_score[(ni, nj)] = tentative_g
                f = tentative_g + heuristic(ni, nj)
                heapq.heappush(open_set, (f, (ni, nj)))
    return None

def _init_path(pose):
    global _path, _next_wp
    start_xy = (pose[0], pose[1])
    goal_xy = (GOAL[0], GOAL[1])
    _path = _plan_path(start_xy, goal_xy)
    if _path is None:
        _path = [start_xy, goal_xy]
    _next_wp = 1
    print(f"DBG path pts={len(_path)}")

def controller(t, pose, env):
    global _path, _next_wp, _start_wait

    # initialise wait timer on first call
    if _start_wait is None:
        _start_wait = t

    # stay still for the first _WAIT_TIME seconds
    if t - _start_wait < _WAIT_TIME:
        # keep orientation towards the first waypoint while waiting
        if _path is None:
            _init_path(pose)
        tx, ty = _path[1] if len(_path) > 1 else (GOAL[0], GOAL[1])
        target_yaw = math.atan2(ty - pose[1], tx - pose[0])
        e = math.atan2(math.sin(target_yaw - pose[2]), math.cos(target_yaw - pose[2]))
        w = max(-_MAX_ANG, min(_MAX_ANG, 1.5 * e))
        return 0.0, w, False

    # after waiting, initialise path if not yet done
    if _path is None:
        _init_path(pose)

    # waypoint following
    if _next_wp >= len(_path):
        # final alignment to goal yaw
        e = math.atan2(math.sin(GOAL[2] - pose[2]), math.cos(GOAL[2] - pose[2]))
        if abs(e) < 0.05:
            return 0.0, 0.0, True
        w = max(-0.6, min(0.6, 1.5 * e))
        return 0.0, w, False

    tx, ty = _path[_next_wp]
    dx, dy = tx - pose[0], ty - pose[1]
    dist = math.hypot(dx, dy)
    target_yaw = math.atan2(dy, dx)
    e = math.atan2(math.sin(target_yaw - pose[2]), math.cos(target_yaw - pose[2]))

    if _next_wp < len(_path) - 1 and dist < 0.35:
        _next_wp += 1
        print(f"DBG wp {_next_wp} reached")
        return 0.0, 0.0, False

    if abs(e) > 0.35:
        v = 0.0
    else:
        v = min(_MAX_SPEED, 0.5 * dist + 0.1)

    w = max(-_MAX_ANG, min(_MAX_ANG, 1.5 * e))
    print(f"DBG t={t:.2f} pose=({pose[0]:.2f},{pose[1]:.2f},{pose[2]:.2f}) wp_idx={_next_wp} dist={dist:.2f} e={e:.2f} v={v:.2f} w={w:.2f}")
    return v, w, False

# ========================= [END EDIT REGION] ===============================
```