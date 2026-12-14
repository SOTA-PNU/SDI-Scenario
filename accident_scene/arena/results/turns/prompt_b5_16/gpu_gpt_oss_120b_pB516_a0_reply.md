```python
# [EDIT REGION] mission controller - modify ONLY this block
# ===========================================================================

import math, heapq

# Global state
_PATH = None          # List of (x, y) waypoints from START to GOAL
_PATH_IDX = 0         # Index of the next waypoint to head to
_CLEARANCE = 0.6      # Required clearance from static map (m)
_GRID_RES = 0.5       # Grid resolution for A* (m)


def _wrap_angle(a):
    """Wrap angle to [-π, π]."""
    return math.atan2(math.sin(a), math.cos(a))


def _clamp(v, lo, hi):
    return max(lo, min(hi, v))


def _heuristic(a, b):
    return math.hypot(a[0] - b[0], a[1] - b[1])


def _grid_coords(x, y, x0, y0):
    """Convert world (x,y) to integer grid indices."""
    return int(round((x - x0) / _GRID_RES)), int(round((y - y0) / _GRID_RES))


def _world_coords(ix, iy, x0, y0):
    """Convert grid indices back to world (x,y)."""
    return x0 + ix * _GRID_RES, y0 + iy * _GRID_RES


def _plan_path():
    """A* on a uniform grid respecting static map clearance.
    Returns a list of (x, y) from START to GOAL inclusive, or None if failed.
    """
    wx0, wx1, wy0, wy1 = WALLS
    x_min = wx0 + _CLEARANCE
    x_max = wx1 - _CLEARANCE
    y_min = wy0 + _CLEARANCE
    y_max = wy1 - _CLEARANCE

    nx = int(math.floor((x_max - x_min) / _GRID_RES)) + 1
    ny = int(math.floor((y_max - y_min) / _GRID_RES)) + 1

    def cell_free(ix, iy):
        x, y = _world_coords(ix, iy, x_min, y_min)
        return map_clearance(x, y) >= _CLEARANCE

    sx, sy = _grid_coords(START[0], START[1], x_min, y_min)
    gx, gy = _grid_coords(GOAL[0], GOAL[1], x_min, y_min)

    open_set = []
    heapq.heappush(open_set, (0 + _heuristic((sx, sy), (gx, gy)), 0, (sx, sy)))
    came_from = {}
    g_score = {(sx, sy): 0}
    visited = set()
    neigh = [(-1, -1), (-1, 0), (-1, 1), (0, -1), (0, 1), (1, -1), (1, 0), (1, 1)]

    while open_set:
        _, cur_g, (cx, cy) = heapq.heappop(open_set)
        if (cx, cy) in visited:
            continue
        visited.add((cx, cy))
        if (cx, cy) == (gx, gy):
            # Reconstruct path
            path = []
            cur = (gx, gy)
            while cur != (sx, sy):
                xw, yw = _world_coords(cur[0], cur[1], x_min, y_min)
                path.append((xw, yw))
                cur = came_from[cur]
            path.append((START[0], START[1]))
            path.reverse()
            # Simplify
            return _path_simplify(path)

        for dx, dy in neigh:
            nx_i, ny_i = cx + dx, cy + dy
            if not (0 <= nx_i < nx and 0 <= ny_i < ny):
                continue
            if not cell_free(nx_i, ny_i):
                continue
            tentative_g = cur_g + _heuristic((cx, cy), (nx_i, ny_i))
            if tentative_g < g_score.get((nx_i, ny_i), math.inf):
                g_score[(nx_i, ny_i)] = tentative_g
                f = tentative_g + _heuristic((nx_i, ny_i), (gx, gy))
                heapq.heappush(open_set, (f, tentative_g, (nx_i, ny_i)))
                came_from[(nx_i, ny_i)] = (cx, cy)
    return None


def _path_simplify(path):
    """Greedy removal of intermediate points while keeping segment clearance."""
    if not path:
        return []
    kept = [path[0]]
    for i in range(1, len(path)):
        if segment_clearance(kept[-1], path[i]) >= _CLEARANCE:
            continue
        kept.append(path[i - 1])
    if kept[-1] != path[-1]:
        kept.append(path[-1])
    return kept


def controller(t, pose, env):
    """Main controller using a pre‑computed static path and choose_command for safety."""
    global _PATH, _PATH_IDX

    # Update debug time (used by the harness)
    _BASE_DBG_STATE["t"] = t

    # Compute static path once
    if _PATH is None:
        _PATH = _plan_path()
        if _PATH is None:
            # Fallback to straight line if planning fails
            _PATH = [(START[0], START[1]), (GOAL[0], GOAL[1])]
        total_len = sum(math.hypot(_PATH[i + 1][0] - _PATH[i][0],
                                   _PATH[i + 1][1] - _PATH[i][1]) for i in range(len(_PATH) - 1))
        min_seg = min(segment_clearance(_PATH[i], _PATH[i + 1]) for i in range(len(_PATH) - 1)) \
            if len(_PATH) > 1 else float('inf')
        print(f"DBG path points={len(_PATH)} total_len={total_len:.2f} min_seg_clear={min_seg:.2f}")

    # Advance to next waypoint if we are within the pass radius
    while _PATH_IDX < len(_PATH):
        tx, ty = _PATH[_PATH_IDX]
        if math.hypot(tx - pose[0], ty - pose[1]) < 0.35:
            _PATH_IDX += 1
            continue
        break

    # Goal reached – alignment phase
    if _PATH_IDX >= len(_PATH):
        yaw_err = _wrap_angle(GOAL[2] - pose[2])
        if abs(yaw_err) < 0.05:
            v, w, _ = choose_command(0.0, 0.0, (GOAL[0], GOAL[1]))
            done = (abs(v) < 1e-3 and abs(w) < 1e-3)
            return v, w, done
        else:
            v_cmd = 0.0
            w_cmd = _clamp(1.5 * yaw_err, -0.4, 0.4)
            v, w, _ = choose_command(v_cmd, w_cmd, (GOAL[0], GOAL[1]))
            return v, w, False

    # Normal navigation towards the current waypoint
    tx, ty = _PATH[_PATH_IDX]
    dx = tx - pose[0]
    dy = ty - pose[1]
    dist = math.hypot(dx, dy)
    angle_to_target = math.atan2(dy, dx)
    e = _wrap_angle(angle_to_target - pose[2])

    if abs(e) > 0.35:
        v_cmd = 0.0
        w_cmd = _clamp(1.5 * e, -0.4, 0.4)
    else:
        v_cmd = min(0.3, 0.5 * dist + 0.1)
        w_cmd = _clamp(1.5 * e, -0.4, 0.4)

    # Safety layer – let choose_command handle moving obstacles
    v, w, _ = choose_command(v_cmd, w_cmd, (tx, ty))
    return v, w, False

# ========================= [END EDIT REGION] ===============================
```