```python
# [EDIT REGION] mission controller - modify ONLY this block
# ===========================================================================

import math
import heapq
from collections import deque

# Global state for path planning and waypoint tracking
_path = None          # List of (x, y) waypoints from START to GOAL
_wp_index = 0         # Index of next waypoint in _path

# Parameters
_GRID_STEP = 0.5      # meters, grid resolution for A*
_MIN_CLEARANCE = 0.6  # meters, required clearance from static map for points and segments


def _grid_coords(x, y):
    """Convert world coordinates to integer grid indices."""
    wx0, wx1, wy0, wy1 = WALLS
    ix = int(math.floor((x - wx0) / _GRID_STEP))
    iy = int(math.floor((y - wy0) / _GRID_STEP))
    return ix, iy


def _world_from_grid(ix, iy):
    wx0, _, wy0, _ = WALLS
    return wx0 + (ix + 0.5) * _GRID_STEP, wy0 + (iy + 0.5) * _GRID_STEP


def _is_cell_free(ix, iy):
    """Check if the centre of the grid cell has enough static clearance."""
    x, y = _world_from_grid(ix, iy)
    return map_clearance(x, y) >= _MIN_CLEARANCE


def _neighbors(ix, iy):
    for dx in (-1, 0, 1):
        for dy in (-1, 0, 1):
            if dx == 0 and dy == 0:
                continue
            nx, ny = ix + dx, iy + dy
            # stay inside walls
            wx0, wx1, wy0, wy1 = WALLS
            wx = wx0 + (nx + 0.5) * _GRID_STEP
            wy = wy0 + (ny + 0.5) * _GRID_STEP
            if not (wx0 <= wx <= wx1 and wy0 <= wy <= wy1):
                continue
            if not _is_cell_free(nx, ny):
                continue
            # segment clearance between centres
            if segment_clearance(_world_from_grid(ix, iy), _world_from_grid(nx, ny)) >= _MIN_CLEARANCE:
                yield nx, ny


def _heuristic(ix, iy, gx, gy):
    # Euclidean distance in grid units
    return math.hypot((gx - ix) * _GRID_STEP, (gy - iy) * _GRID_STEP)


def _plan_path():
    """A* search on a coarse grid to obtain a static collision‑free path.
    Returns list of (x, y) waypoints including START and GOAL.
    """
    sx, sy, _ = START
    gx, gy, _ = GOAL
    s_ix, s_iy = _grid_coords(sx, sy)
    g_ix, g_iy = _grid_coords(gx, gy)

    open_set = []
    heapq.heappush(open_set, (0.0, s_ix, s_iy))
    came_from = {}
    g_score = {(s_ix, s_iy): 0.0}
    f_score = {(s_ix, s_iy): _heuristic(s_ix, s_iy, g_ix, g_iy)}

    while open_set:
        _, ix, iy = heapq.heappop(open_set)
        if (ix, iy) == (g_ix, g_iy):
            # reconstruct path
            path = []
            cur = (ix, iy)
            while cur != (s_ix, s_iy):
                path.append(_world_from_grid(*cur))
                cur = came_from[cur]
            path.append(_world_from_grid(s_ix, s_iy))
            path.reverse()
            # smooth: try to remove intermediate points if straight segment is clear
            smooth = [path[0]]
            for pt in path[1:]:
                while len(smooth) >= 2 and segment_clearance(smooth[-2], pt) >= _MIN_CLEARANCE:
                    smooth.pop()
                smooth.append(pt)
            return smooth

        for nx, ny in _neighbors(ix, iy):
            tentative_g = g_score[(ix, iy)] + math.hypot((nx - ix) * _GRID_STEP, (ny - iy) * _GRID_STEP)
            if (nx, ny) not in g_score or tentative_g < g_score[(nx, ny)]:
                came_from[(nx, ny)] = (ix, iy)
                g_score[(nx, ny)] = tentative_g
                f = tentative_g + _heuristic(nx, ny, g_ix, g_iy)
                heapq.heappush(open_set, (f, nx, ny))

    # No path found
    return None


def _init_path():
    global _path, _wp_index
    _path = _plan_path()
    _wp_index = 0
    if _path is None:
        print("DBG path planning failed: no static path found")
    else:
        total_len = sum(math.hypot(_path[i+1][0]-_path[i][0], _path[i+1][1]-_path[i][1]) for i in range(len(_path)-1))
        min_seg_clear = min(segment_clearance(_path[i], _path[i+1]) for i in range(len(_path)-1)) if len(_path) > 1 else float('inf')
        print(f"DBG path planning success: points={len(_path)} length={total_len:.2f} min_clear={min_seg_clear:.2f}")


def _next_target(pose):
    """Return the current waypoint target (x, y). Advance index when close."""
    global _wp_index
    if _path is None:
        return GOAL[:2]
    x, y, _ = pose
    # advance past waypoints that are already passed
    while _wp_index < len(_path) and math.hypot(x - _path[_wp_index][0], y - _path[_wp_index][1]) < 0.35:
        _wp_index += 1
    if _wp_index >= len(_path):
        return GOAL[:2]
    return _path[_wp_index]


def controller(t, pose, env):
    """Main controller.
    Uses a static A* path, follows it with the provided follow law, and relies on
    choose_command() for dynamic obstacle handling.
    """
    global _path
    if _path is None:
        _init_path()

    # Determine current target waypoint
    tx, ty = _next_target(pose)
    x, y, yaw = pose

    # Distance and heading error to target
    dx, dy = tx - x, ty - y
    dist = math.hypot(dx, dy)
    angle_to_target = math.atan2(dy, dx)
    e = math.atan2(math.sin(angle_to_target - yaw), math.cos(angle_to_target - yaw))

    # Follow law (same as description)
    if abs(e) > 0.35:
        v_follow = 0.0
        w_follow = max(-0.4, min(0.4, 1.5 * e))
    else:
        v_follow = min(0.3, 0.5 * dist + 0.1)
        w_follow = max(-0.4, min(0.4, 1.5 * e))

    # Goal alignment handling – when we are near the final goal
    gx, gy, gyaw = GOAL
    goal_dist = math.hypot(x - gx, y - gy)
    if goal_dist < 0.25:
        # rotate in place to match goal yaw
        e_goal = math.atan2(math.sin(gyaw - yaw), math.cos(gyaw - yaw))
        if abs(e_goal) > 0.05:
            v_follow = 0.0
            w_follow = max(-0.4, min(0.4, 1.5 * e_goal))
        else:
            # ask chooser to stop; if it returns zero velocities we are done
            v, w, info = choose_command(0.0, 0.0, (gx, gy))
            done = (abs(v) < 1e-3 and abs(w) < 1e-3)
            return v, w, done

    # Ask the safety‑aware chooser
    v, w, info = choose_command(v_follow, w_follow, (tx, ty))
    return v, w, False


# ========================= [END EDIT REGION] ===============================
```