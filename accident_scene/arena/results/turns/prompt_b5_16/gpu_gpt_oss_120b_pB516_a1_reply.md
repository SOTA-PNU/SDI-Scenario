```python
# [EDIT REGION] mission controller - modify ONLY this block
# ===========================================================================

import math
import heapq
import numpy as np

# Global state
_path = None            # List of waypoints (x, y) from start to goal
_path_idx = 0           # Index of next waypoint in _path
_detour_target = None   # Temporary detour point when waiting for moving object

# Parameters
_GRID_STEP = 0.5        # Grid resolution for path planning (meters)
_CLEARANCE = 0.6        # Minimum clearance from static map for robot body (meters)
_PASS_RADIUS = 0.35     # Radius to consider waypoint reached (meters)
_DETOUR_OFFSET = 0.6    # Lateral offset when detouring around moving object (meters)

def _plan_path():
    """Plan a path on a grid using A* respecting static map clearance.
    Returns list of (x, y) points including start and goal.
    """
    x_min, x_max, y_min, y_max = WALLS
    # shrink bounds by clearance to keep robot inside
    x_min += _CLEARANCE
    x_max -= _CLEARANCE
    y_min += _CLEARANCE
    y_max -= _CLEARANCE
    nx = int(math.floor((x_max - x_min) / _GRID_STEP))
    ny = int(math.floor((y_max - y_min) / _GRID_STEP))
    def idx_to_xy(ix, iy):
        return (x_min + (ix + 0.5) * _GRID_STEP,
                y_min + (iy + 0.5) * _GRID_STEP)
    # precompute free cells
    free = np.full((nx, ny), False, dtype=bool)
    for ix in range(nx):
        for iy in range(ny):
            x, y = idx_to_xy(ix, iy)
            if map_clearance(x, y) >= _CLEARANCE:
                free[ix, iy] = True
    sx, sy = START[0], START[1]
    gx, gy = GOAL[0], GOAL[1]
    sx_ix = int((sx - x_min) / _GRID_STEP)
    sy_iy = int((sy - y_min) / _GRID_STEP)
    gx_ix = int((gx - x_min) / _GRID_STEP)
    gy_iy = int((gy - y_min) / _GRID_STEP)
    sx_ix = max(0, min(nx - 1, sx_ix))
    sy_iy = max(0, min(ny - 1, sy_iy))
    gx_ix = max(0, min(nx - 1, gx_ix))
    gy_iy = max(0, min(ny - 1, gy_iy))
    if not free[sx_ix, sy_iy] or not free[gx_ix, gy_iy]:
        print("DBG path planning failed: start or goal not free")
        return None
    open_set = []
    heapq.heappush(open_set, (0.0, 0.0, (sx_ix, sy_iy)))
    came_from = {}
    g_score = {(sx_ix, sy_iy): 0.0}
    while open_set:
        _, cur_g, (ix, iy) = heapq.heappop(open_set)
        if (ix, iy) == (gx_ix, gy_iy):
            path = []
            while (ix, iy) != (sx_ix, sy_iy):
                path.append(idx_to_xy(ix, iy))
                ix, iy = came_from[(ix, iy)]
            path.append(idx_to_xy(sx_ix, sy_iy))
            path.reverse()
            return path
        for dx in (-1, 0, 1):
            for dy in (-1, 0, 1):
                if dx == 0 and dy == 0:
                    continue
                nx_ix, ny_iy = ix + dx, iy + dy
                if not (0 <= nx_ix < nx and 0 <= ny_iy < ny):
                    continue
                if not free[nx_ix, ny_iy]:
                    continue
                step_cost = _GRID_STEP * math.hypot(dx, dy)
                tentative_g = cur_g + step_cost
                if (nx_ix, ny_iy) not in g_score or tentative_g < g_score[(nx_ix, ny_iy)]:
                    g_score[(nx_ix, ny_iy)] = tentative_g
                    gx_c, gy_c = idx_to_xy(gx_ix, gy_iy)
                    nx_c, ny_c = idx_to_xy(nx_ix, ny_iy)
                    f = tentative_g + math.hypot(gx_c - nx_c, gy_c - ny_c)
                    heapq.heappush(open_set, (f, tentative_g, (nx_ix, ny_iy)))
                    came_from[(nx_ix, ny_iy)] = (ix, iy)
    print("DBG path planning failed: no path found")
    return None

def _simplify_path(path):
    if not path:
        return path
    simplified = [path[0]]
    i = 0
    while i < len(path) - 1:
        j = len(path) - 1
        while j > i + 1:
            if segment_clearance(simplified[-1], path[j]) >= _CLEARANCE:
                break
            j -= 1
        simplified.append(path[j])
        i = j
    return simplified

def _point_to_segment_dist(px, py, x1, y1, x2, y2):
    dx = x2 - x1
    dy = y2 - y1
    if dx == dy == 0:
        return math.hypot(px - x1, py - y1)
    t = ((px - x1) * dx + (py - y1) * dy) / (dx * dx + dy * dy)
    t = max(0.0, min(1.0, t))
    proj_x = x1 + t * dx
    proj_y = y1 + t * dy
    return math.hypot(px - proj_x, py - proj_y)

def controller(t, pose, env):
    global _path, _path_idx, _detour_target
    # Initialise path on first call
    if _path is None:
        raw_path = _plan_path()
        if raw_path is None:
            raw_path = [(pose[0], pose[1]), (GOAL[0], GOAL[1])]
        _path = _simplify_path(raw_path)
        _path_idx = 0
        print(f"DBG planned path with {len(_path)} points")
    x, y, yaw = pose
    # Choose navigation target
    if _detour_target is not None:
        target_xy = _detour_target
        if math.hypot(x - target_xy[0], y - target_xy[1]) < _PASS_RADIUS:
            _detour_target = None
    else:
        while _path_idx < len(_path) - 1:
            nxt = _path[_path_idx + 1]
            if math.hypot(x - nxt[0], y - nxt[1]) < _PASS_RADIUS:
                _path_idx += 1
            else:
                break
        if _path_idx >= len(_path) - 1:
            target_xy = (GOAL[0], GOAL[1])
        else:
            target_xy = _path[_path_idx + 1]
    dx = target_xy[0] - x
    dy = target_xy[1] - y
    dist = math.hypot(dx, dy)
    angle_to_target = math.atan2(dy, dx)
    e = math.atan2(math.sin(angle_to_target - yaw), math.cos(angle_to_target - yaw))
    # Follow law from the spec
    if abs(e) > 0.35:
        v_follow = 0.0
        w_follow = max(-0.4, min(0.4, 1.5 * e))
    else:
        v_follow = min(0.3, 0.5 * dist + 0.1)
        w_follow = max(-0.4, min(0.4, 1.5 * e))
    # Final goal alignment
    if _path_idx >= len(_path) - 1:
        goal_dist = math.hypot(x - GOAL[0], y - GOAL[1])
        if goal_dist < MISSION["position_tolerance_m"]:
            e_yaw = math.atan2(math.sin(GOAL[2] - yaw), math.cos(GOAL[2] - yaw))
            v_follow = 0.0
            w_follow = max(-0.4, min(0.4, 1.5 * e_yaw))
            target_xy = (GOAL[0], GOAL[1])
    v, w, _info = choose_command(v_follow, w_follow, target_xy)
    # Detour logic when stopped but not at goal
    if (abs(v) < 1e-3 and abs(w) < 1e-3 and
        not (_path_idx >= len(_path) - 1 and
             math.hypot(x - GOAL[0], y - GOAL[1]) < MISSION["position_tolerance_m"])):
        objs = observed_objects()
        need_detour = False
        for o in objs:
            if o["vel_ok"] and o["speed"] > 0.1 and o["dist"] < 2.0:
                d_line = _point_to_segment_dist(o["x"], o["y"], x, y,
                                               target_xy[0], target_xy[1])
                if d_line < 0.5:
                    need_detour = True
                    break
        if need_detour and _detour_target is None:
            perp_x, perp_y = -dy, dx
            norm = math.hypot(perp_x, perp_y)
            if norm > 0:
                perp_x /= norm
                perp_y /= norm
                cand1 = (x + perp_x * _DETOUR_OFFSET, y + perp_y * _DETOUR_OFFSET)
                cand2 = (x - perp_x * _DETOUR_OFFSET, y - perp_y * _DETOUR_OFFSET)
                clearance1 = segment_clearance((x, y), cand1)
                clearance2 = segment_clearance((x, y), cand2)
                if clearance1 >= _CLEARANCE:
                    _detour_target = cand1
                elif clearance2 >= _CLEARANCE:
                    _detour_target = cand2
                if _detour_target is not None:
                    print(f"DBG detour to {_detour_target}")
    # Completion check
    done = False
    if _path_idx >= len(_path) - 1:
        goal_dist = math.hypot(x - GOAL[0], y - GOAL[1])
        yaw_err = abs(math.atan2(math.sin(GOAL[2] - yaw), math.cos(GOAL[2] - yaw)))
        if goal_dist < MISSION["position_tolerance_m"] and yaw_err < 0.05:
            v0, w0, _ = choose_command(0.0, 0.0, (GOAL[0], GOAL[1]))
            if abs(v0) < 1e-3 and abs(w0) < 1e-3:
                done = True
                v, w = 0.0, 0.0
    return v, w, done

# ========================= [END EDIT REGION] ===============================
```