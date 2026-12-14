```python
# [EDIT REGION] mission controller - modify ONLY this block
# ===========================================================================

import math
import heapq

# ---- global state ---------------------------------------------------------
_PATH = None                # list of (x, y) waypoints from START to GOAL
_PATH_IDX = 0               # index of the segment we are currently on
_LOOKAHEAD = 1.0            # meters ahead on the path to aim for
_MIN_CLEARANCE = 0.6        # required clearance from static map (m)
_ALIGNING = False           # True when we are in final yaw‑alignment phase

def _wrap_angle(a):
    """Wrap angle to [-π, π]."""
    return math.atan2(math.sin(a), math.cos(a))

def _grid_a_star(start, goal):
    """Simple 8‑connected A* on a uniform grid (resolution 0.5 m)."""
    wx0, wx1, wy0, wy1 = WALLS
    res = 0.5
    def to_idx(p):
        return (int(round((p[0] - wx0) / res)), int(round((p[1] - wy0) / res)))
    def to_world(ix, iy):
        return (wx0 + ix * res, wy0 + iy * res)
    s_ix, s_iy = to_idx(start)
    g_ix, g_iy = to_idx(goal)
    def free(ix, iy):
        x, y = to_world(ix, iy)
        if not (wx0 + 0.01 <= x <= wx1 - 0.01 and wy0 + 0.01 <= y <= wy1 - 0.01):
            return False
        return map_clearance(x, y) >= _MIN_CLEARANCE
    if not free(s_ix, s_iy) or not free(g_ix, g_iy):
        return None
    frontier = [(0.0, (s_ix, s_iy))]
    came_from = {}
    cost_sofar = {(s_ix, s_iy): 0.0}
    while frontier:
        _, current = heapq.heappop(frontier)
        if current == (g_ix, g_iy):
            break
        cx, cy = current
        for dx in (-1, 0, 1):
            for dy in (-1, 0, 1):
                if dx == 0 and dy == 0:
                    continue
                nx, ny = cx + dx, cy + dy
                if not free(nx, ny):
                    continue
                step = math.hypot(dx, dy) * res
                new_cost = cost_sofar[current] + step
                if (nx, ny) not in cost_sofar or new_cost < cost_sofar[(nx, ny)]:
                    cost_sofar[(nx, ny)] = new_cost
                    priority = new_cost + math.hypot(g_ix - nx, g_iy - ny) * res
                    heapq.heappush(frontier, (priority, (nx, ny)))
                    came_from[(nx, ny)] = current
    if (g_ix, g_iy) not in came_from:
        return None
    path = []
    cur = (g_ix, g_iy)
    while cur != (s_ix, s_iy):
        path.append(to_world(*cur))
        cur = came_from[cur]
    path.append(to_world(s_ix, s_iy))
    path.reverse()
    return path

def _simplify_path(path):
    """Remove unnecessary intermediate points while keeping segment clearance."""
    if not path:
        return path
    simplified = [path[0]]
    i = 0
    while i < len(path) - 1:
        j = len(path) - 1
        while j > i + 1:
            if segment_clearance(simplified[-1], path[j]) >= _MIN_CLEARANCE:
                break
            j -= 1
        simplified.append(path[j])
        i = j
    return simplified

def _init_path():
    """Compute and store a safe path from START to GOAL."""
    global _PATH, _PATH_IDX
    raw = _grid_a_star(START[:2], GOAL[:2])
    if raw is None:
        print("DBG path planning failed: no A* solution")
        _PATH = []
        return
    _PATH = _simplify_path(raw)
    _PATH_IDX = 0
    total_len = sum(math.hypot(_PATH[i+1][0] - _PATH[i][0],
                               _PATH[i+1][1] - _PATH[i][1]) for i in range(len(_PATH)-1))
    min_seg_clear = min(segment_clearance(_PATH[i], _PATH[i+1]) for i in range(len(_PATH)-1))
    print(f"DBG path computed: {len(_PATH)} pts, length {total_len:.2f} m, min clearance {min_seg_clear:.2f} m")

def _advance_along_path(x, y):
    """Advance the waypoint index and return a look‑ahead target."""
    global _PATH_IDX
    while _PATH_IDX < len(_PATH) - 1:
        nx, ny = _PATH[_PATH_IDX + 1]
        if math.hypot(nx - x, ny - y) < 0.35:
            _PATH_IDX += 1
        else:
            break
    acc = 0.0
    cur_x, cur_y = x, y
    idx = _PATH_IDX
    while idx < len(_PATH) - 1:
        nx, ny = _PATH[idx + 1]
        seg_len = math.hypot(nx - cur_x, ny - cur_y)
        if acc + seg_len >= _LOOKAHEAD:
            ratio = (_LOOKAHEAD - acc) / seg_len if seg_len > 0 else 0.0
            tx = cur_x + ratio * (nx - cur_x)
            ty = cur_y + ratio * (ny - cur_y)
            return (tx, ty)
        acc += seg_len
        cur_x, cur_y = nx, ny
        idx += 1
    return GOAL[:2]

def controller(t, pose, env):
    """Main mission controller."""
    global _PATH, _PATH_IDX, _ALIGNING

    # initialise path once
    if _PATH is None:
        _init_path()
        if not _PATH:
            return 0.0, 0.0, False

    x, y, yaw = pose

    # distance to final goal
    goal_dx = GOAL[0] - x
    goal_dy = GOAL[1] - y
    goal_dist = math.hypot(goal_dx, goal_dy)

    # enter final alignment mode when we are inside the goal disc
    if goal_dist < 0.25:
        _ALIGNING = True

    if _ALIGNING:
        # final yaw alignment (with a tiny backward motion for safety)
        e_goal = _wrap_angle(GOAL[2] - yaw)
        v_f = -0.08 if abs(e_goal) > 0.05 else 0.0
        w_f = max(-0.4, min(0.4, 1.5 * e_goal))
        v, w, info = choose_command(v_f, w_f, GOAL[:2])
        done = (abs(e_goal) < 0.05) and v == 0.0 and w == 0.0
        return v, w, done

    # normal path‑following
    target_xy = _advance_along_path(x, y)

    dx = target_xy[0] - x
    dy = target_xy[1] - y
    dist = math.hypot(dx, dy)
    e = _wrap_angle(math.atan2(dy, dx) - yaw)

    if abs(e) > 0.35:
        v_f = 0.0
        w_f = max(-0.4, min(0.4, 1.5 * e))
    else:
        v_f = min(0.3, 0.5 * dist + 0.1)
        w_f = max(-0.4, min(0.4, 1.5 * e))

    v, w, info = choose_command(v_f, w_f, target_xy)
    return v, w, False
# ========================= [END EDIT REGION] ===============================
```