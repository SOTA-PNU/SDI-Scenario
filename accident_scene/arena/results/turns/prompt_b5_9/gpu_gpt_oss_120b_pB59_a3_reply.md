```python
# [EDIT REGION] mission controller - modify ONLY this block
# ===========================================================================

import math
import heapq
import numpy as np

_path = None
_next_wp = 0
_avoid_mode = False
_avoid_dir = 0.0
_avoid_until = 0.0

_GRID_RES = 0.5
_MIN_CLEAR = 0.8
_SAFETY_DIST = 0.8      # trigger distance for dynamic obstacle
_AVOID_DURATION = 1.0
_AVOID_CLEAR = 1.5
_MAX_SPEED = 0.6
_MAX_ANG = 0.8
_GOAL_TOL = 0.25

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
    neighbor_offsets = [(-1, -1), (-1, 0), (-1, 1), (0, -1), (0, 1), (1, -1), (1, 0), (1, 1)]
    def world_to_idx(px, py):
        i = int(round((px - wx0) / _GRID_RES))
        j = int(round((py - wy0) / _GRID_RES))
        i = max(0, min(i, len(xs)-1))
        j = max(0, min(j, len(ys)-1))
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
    _path = _plan_path((pose[0], pose[1]), (GOAL[0], GOAL[1]))
    if _path is None:
        _path = [(pose[0], pose[1]), (GOAL[0], GOAL[1])]
    _next_wp = 1
    min_cl = min(segment_clearance(_path[i], _path[i+1]) for i in range(len(_path)-1)) if len(_path)>1 else 0
    total_len = sum(math.hypot(_path[i+1][0]-_path[i][0], _path[i+1][1]-_path[i][1]) for i in range(len(_path)-1))
    print(f"DBG path pts={len(_path)} length={total_len:.2f} min_clear={min_cl:.2f}")

def _sensor_obstacle(pose):
    pts_front = lidar2d_points('front')
    pts_back = lidar2d_points('back')
    if pts_front.size == 0 and pts_back.size == 0:
        return None
    pts = np.vstack([pts_front, pts_back]) if pts_front.size and pts_back.size else (pts_front if pts_front.size else pts_back)
    world_pts = to_world(pts, pose)
    unmapped = unmapped_points(world_pts, margin=0.1)
    if unmapped.size == 0:
        return None
    dists = np.hypot(unmapped[:,0] - pose[0], unmapped[:,1] - pose[1])
    idx = int(np.argmin(dists))
    return (unmapped[idx,0], unmapped[idx,1], dists[idx])

def controller(t, pose, env):
    global _path, _next_wp, _avoid_mode, _avoid_dir, _avoid_until
    if _path is None:
        _init_path(pose)
    tx, ty = _path[_next_wp]
    dx, dy = tx - pose[0], ty - pose[1]
    dist = math.hypot(dx, dy)
    target_yaw = math.atan2(dy, dx)
    e = math.atan2(math.sin(target_yaw - pose[2]), math.cos(target_yaw - pose[2]))
    # Dynamic obstacle detection only when not sharply turning
    if abs(e) <= 0.35:
        obs = _sensor_obstacle(pose)
        if obs is not None:
            ox, oy, odist = obs
            angle_to_obs = math.atan2(oy - pose[1], ox - pose[0])
            rel_angle = math.atan2(math.sin(angle_to_obs - pose[2]), math.cos(angle_to_obs - pose[2]))
            if odist < _SAFETY_DIST:
                if not _avoid_mode:
                    _avoid_mode = True
                    _avoid_dir = -math.copysign(1.0, rel_angle)
                    _avoid_until = t + _AVOID_DURATION
                    print(f"DBG avoid start dist={odist:.2f} rel_angle={rel_angle:.2f}")
            elif _avoid_mode and odist > _AVOID_CLEAR and t >= _avoid_until:
                _avoid_mode = False
                print(f"DBG avoid cleared dist={odist:.2f}")
        else:
            if _avoid_mode and t >= _avoid_until:
                _avoid_mode = False
                print("DBG avoid cleared no obs")
    if _avoid_mode:
        v = 0.0
        w = _avoid_dir * _MAX_ANG
        return v, w, False
    if _next_wp < len(_path)-1 and dist < 0.35:
        _next_wp += 1
        print(f"DBG wp { _next_wp } reached, next={_path[_next_wp] if _next_wp < len(_path) else 'goal'}")
        return 0.0, 0.0, False
    if _next_wp >= len(_path):
        gx, gy, gyaw = GOAL
        e_align = math.atan2(math.sin(gyaw - pose[2]), math.cos(gyaw - pose[2]))
        if abs(e_align) < 0.05:
            return 0.0, 0.0, True
        w = max(-0.6, min(0.6, 1.5 * e_align))
        return 0.0, w, False
    if abs(e) > 0.35:
        v = 0.0
    else:
        v = min(_MAX_SPEED, 0.5 * dist + 0.1)
    w = max(-_MAX_ANG, min(_MAX_ANG, 1.5 * e))
    print(f"DBG t={t:.2f} pose=({pose[0]:.2f},{pose[1]:.2f},{pose[2]:.2f}) wp_idx={_next_wp} dist={dist:.2f} e={e:.2f} v={v:.2f} w={w:.2f}")
    return v, w, False

# ========================= [END EDIT REGION] ===============================
```