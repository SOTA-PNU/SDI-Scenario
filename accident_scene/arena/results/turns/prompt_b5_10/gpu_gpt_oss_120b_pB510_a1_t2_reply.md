```python
# [EDIT REGION] mission controller - modify ONLY this block
# ===========================================================================

import math
import numpy as np
import heapq
from collections import deque

_path = None            # list of (x, y) waypoints including goal
_wp_idx = 0             # current waypoint index
_sidestep_target = None  # temporary waypoint to avoid a dynamic obstacle
_wait_start = None      # time when we started waiting for a dynamic obstacle

def wrap_angle(a):
    return math.atan2(math.sin(a), math.cos(a))

def compute_path():
    """A* grid path planning with at least 1.0 m clearance."""
    margin = 0.5
    res = 0.3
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

    # clearance grid
    clearance = np.full((nx, ny), -1.0)
    for ix in range(nx):
        for iy in range(ny):
            x, y = idx_to_world(ix, iy)
            clearance[ix, iy] = map_clearance(x, y)

    traversable = clearance >= 1.0

    open_set = []
    heapq.heappush(open_set, (0.0, (sx_i, sy_i)))
    came_from = {}
    g_score = {(sx_i, sy_i): 0.0}

    def heuristic(ix, iy):
        x, y = idx_to_world(ix, iy)
        return math.hypot(gx - x, gy - y)

    while open_set:
        _, cur = heapq.heappop(open_set)
        if cur == (gx_i, gy_i):
            break
        cx, cy = cur
        for dx, dy in [(-1,0),(1,0),(0,-1),(0,1),(-1,-1),(1,1),(-1,1),(1,-1)]:
            nx_i, ny_i = cx+dx, cy+dy
            if 0 <= nx_i < nx and 0 <= ny_i < ny and traversable[nx_i, ny_i]:
                tentative = g_score[cur] + math.hypot(dx*res, dy*res)
                neighbor = (nx_i, ny_i)
                if tentative < g_score.get(neighbor, 1e9):
                    came_from[neighbor] = cur
                    g_score[neighbor] = tentative
                    f = tentative + heuristic(nx_i, ny_i)
                    heapq.heappush(open_set, (f, neighbor))

    cur = (gx_i, gy_i)
    if cur not in came_from:
        return []

    cells = []
    while cur != (sx_i, sy_i):
        cells.append(cur)
        cur = came_from[cur]
    cells.append((sx_i, sy_i))
    cells.reverse()
    path = [idx_to_world(ix, iy) for (ix, iy) in cells]
    path.append((gx, gy))
    return path

def get_dynamic_points(pose):
    """Return world points of unmapped (dynamic) obstacles from all lidar sensors."""
    pts2d = []
    for which in ["front", "back"]:
        pts = lidar2d_points(which)
        if pts.size:
            pts2d.append(pts)
    if pts2d:
        pts2d = np.concatenate(pts2d, axis=0)
    else:
        pts2d = np.zeros((0,2))

    pts3d = lidar3d_points()
    if pts3d.size:
        mask = (pts3d[:,2] > 0.1) & (pts3d[:,2] < 2.0)
        pts3d = pts3d[mask][:, :2]
        pts = np.concatenate([pts2d, pts3d], axis=0) if pts2d.size else pts3d
    else:
        pts = pts2d

    if pts.size == 0:
        return np.zeros((0,2))
    world = to_world(pts, pose)
    dyn = unmapped_points(world, margin=0.2)
    return dyn

def controller(t, pose, env):
    global _path, _wp_idx, _sidestep_target, _wait_start
    if _path is None:
        _path = compute_path()
        _wp_idx = 0
        print("DBG path points", len(_path))
        if not _path:
            return 0.0, 0.0, True

    x, y, yaw = pose
    dyn_pts = get_dynamic_points(pose)
    nearest_dist = 1e9
    if dyn_pts.size:
        nearest_dist = np.hypot(dyn_pts[:,0]-x, dyn_pts[:,1]-y).min()

    safety_radius = 2.0          # distance at which we consider a dynamic obstacle dangerous
    wait_time = 2.0              # seconds to wait before trying a sidestep

    if nearest_dist < safety_radius:
        # start or continue waiting
        if _wait_start is None:
            _wait_start = t
        if t - _wait_start < wait_time:
            v, w = 0.0, 0.0
            dbg_state = "WAIT"
        else:
            # after waiting, try a sidestep maneuver
            if _sidestep_target is None:
                left_angle = yaw + math.pi/2
                right_angle = yaw - math.pi/2
                left_pt = (x + 1.5 * math.cos(left_angle), y + 1.5 * math.sin(left_angle))
                right_pt = (x + 1.5 * math.cos(right_angle), y + 1.5 * math.sin(right_angle))
                left_clear = map_clearance(*left_pt)
                right_clear = map_clearance(*right_pt)
                if left_clear >= right_clear and left_clear >= 1.0:
                    _sidestep_target = left_pt
                elif right_clear >= 1.0:
                    _sidestep_target = right_pt
                else:
                    _sidestep_target = (x - 1.0 * math.cos(yaw), y - 1.0 * math.sin(yaw))

            tx, ty = _sidestep_target
            dx, dy = tx - x, ty - y
            dist = math.hypot(dx, dy)
            target_ang = math.atan2(dy, dx)
            e = wrap_angle(target_ang - yaw)
            if dist < 0.25:
                _sidestep_target = None
                v, w = 0.0, 0.0
                dbg_state = "SIDESTEP_DONE"
            else:
                if abs(e) > 0.35:
                    v = 0.0
                    w = max(-0.8, min(0.8, 1.5 * e))
                else:
                    v = min(0.3, 0.5 * dist + 0.05)
                    w = max(-0.8, min(0.8, 1.5 * e))
                dbg_state = "SIDESTEP"
    else:
        # no immediate dynamic obstacle
        _wait_start = None
        _sidestep_target = None
        tx, ty = _path[_wp_idx]
        dx, dy = tx - x, ty - y
        dist = math.hypot(dx, dy)
        target_ang = math.atan2(dy, dx)
        e = wrap_angle(target_ang - yaw)

        if _wp_idx < len(_path)-1 and dist < 0.35:
            _wp_idx += 1
            tx, ty = _path[_wp_idx]
            dx, dy = tx - x, ty - y
            dist = math.hypot(dx, dy)
            target_ang = math.atan2(dy, dx)
            e = wrap_angle(target_ang - yaw)

        if _wp_idx == len(_path)-1:
            goal_yaw = GOAL[2]
            e_align = wrap_angle(goal_yaw - yaw)
            if abs(e_align) < 0.05:
                print(f"DBG DONE t={t:.2f}")
                return 0.0, 0.0, True
            v = 0.0
            w = max(-0.6, min(0.6, 1.5 * e_align))
            dbg_state = "ALIGN"
        else:
            if abs(e) > 0.35:
                v = 0.0
                w = max(-0.8, min(0.8, 1.5 * e))
            else:
                v = min(0.6, 0.5 * dist + 0.1)
                w = max(-0.8, min(0.8, 1.5 * e))
            dbg_state = "TRACK"

    print(f"DBG t={t:.2f} pose=({x:.2f},{y:.2f},{yaw:.2f}) wp_idx={_wp_idx} state={dbg_state} dyn_dist={nearest_dist:.2f} cmd=({v:.2f},{w:.2f})")
    return v, w, False

# ========================= [END EDIT REGION] ===============================
```