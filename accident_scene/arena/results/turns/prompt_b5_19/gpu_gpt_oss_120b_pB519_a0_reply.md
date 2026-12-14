```python
# [EDIT REGION] mission controller - modify ONLY this block
# ===========================================================================

import math
import heapq

# Global controller state (persistent across calls)
_controller_state = {
    "path": [],   # list of (x, y) waypoints (including start & goal)
    "idx": 0,     # current waypoint index
}

def _wrap_angle(a):
    return math.atan2(math.sin(a), math.cos(a))

def _clamp(v, lo, hi):
    return max(lo, min(hi, v))

def _heuristic(a, b):
    return math.hypot(a[0] - b[0], a[1] - b[1])

def _grid_neighbors(cell, step):
    x, y = cell
    for dx, dy in ((step, 0), (-step, 0), (0, step), (0, -step),
                   (step, step), (step, -step), (-step, step), (-step, -step)):
        yield (x + dx, y + dy)

def _plan_path(start_xy, goal_xy, clearance=0.5, step=0.5):
    """A* on a uniform grid. Cells whose centre has map_clearance >= clearance are free."""
    sx = round(start_xy[0] / step) * step
    sy = round(start_xy[1] / step) * step
    gx = round(goal_xy[0] / step) * step
    gy = round(goal_xy[1] / step) * step
    start = (sx, sy)
    goal = (gx, gy)

    open_set = []
    heapq.heappush(open_set, (0 + _heuristic(start, goal), 0, start))
    came_from = {}
    g_score = {start: 0}

    while open_set:
        _, cur_g, current = heapq.heappop(open_set)
        if current == goal:
            path = [goal]
            while path[-1] != start:
                path.append(came_from[path[-1]])
            path.reverse()
            return path

        for nb in _grid_neighbors(current, step):
            if map_clearance(nb[0], nb[1]) < clearance:
                continue
            tentative_g = cur_g + _heuristic(current, nb)
            if nb not in g_score or tentative_g < g_score[nb] - 1e-12:
                g_score[nb] = tentative_g
                f = tentative_g + _heuristic(nb, goal)
                heapq.heappush(open_set, (f, tentative_g, nb))
                came_from[nb] = current
    return []  # failure

def _simplify_path(raw_path, clearance=0.5):
    """Greedy line‑of‑sight simplification using segment_clearance()."""
    if not raw_path:
        return []
    simplified = [raw_path[0]]
    anchor = raw_path[0]
    for pt in raw_path[1:]:
        if segment_clearance(anchor, pt) >= clearance:
            continue
        if simplified[-1] != anchor:
            anchor = simplified[-1]
        else:
            anchor = pt
        simplified.append(anchor)
    if simplified[-1] != raw_path[-1]:
        simplified.append(raw_path[-1])
    return simplified

def _ensure_path(start_xy, goal_xy):
    """Plan, simplify and verify a path. Tries a few increasing clearances if needed."""
    clearance = 0.5
    for _ in range(3):
        raw = _plan_path(start_xy, goal_xy, clearance=clearance)
        if not raw:
            clearance += 0.1
            continue
        simple = _simplify_path(raw, clearance=clearance)
        cp = check_path(simple, margin_m=0.25)
        if cp["first_bad_segment"] is None and cp["min_gap_map"] >= 0.25:
            return simple
        clearance += 0.1
    return []

def controller(t, pose, env):
    """Main controller.\n    Computes a static A* path once, follows it using the prescribed law,\n    and lets choose_command handle dynamic obstacles.\n    """
    # update debug time and pose history (required by base code)
    _BASE_DBG_STATE["t"] = t
    _BASE_POSES.append((t, pose[0], pose[1], pose[2]))
    while _BASE_POSES and t - _BASE_POSES[0][0] > 1.0:
        _BASE_POSES.pop(0)

    # initialise path if not yet computed
    if not _controller_state["path"]:
        path = _ensure_path((pose[0], pose[1]), (GOAL[0], GOAL[1]))
        if not path:
            return 0.0, 0.0, False
        _controller_state["path"] = path
        _controller_state["idx"] = 0

    path = _controller_state["path"]
    idx = _controller_state["idx"]

    # advance waypoint index when close enough
    while idx < len(path) - 1 and math.hypot(pose[0] - path[idx][0],
                                             pose[1] - path[idx][1]) < 0.35:
        idx += 1
    _controller_state["idx"] = idx

    # ----- goal alignment phase -----
    d_goal = math.hypot(GOAL[0] - pose[0], GOAL[1] - pose[1])
    e_yaw = _wrap_angle(GOAL[2] - pose[2])
    if d_goal <= 0.5:
        if abs(e_yaw) > 0.15:
            v, w, _ = choose_command(0.0,
                                      _clamp(1.5 * e_yaw, -0.4, 0.4),
                                      GOAL[:2])
            return v, w, False
        v, w, info = choose_command(0.0, 0.0, GOAL[:2])
        if v == 0.0 and w == 0.0:
            return 0.0, 0.0, True
        return v, w, False

    # ----- normal path following -----
    target_xy = path[idx]
    dx = target_xy[0] - pose[0]
    dy = target_xy[1] - pose[1]
    dist = math.hypot(dx, dy)
    e = _wrap_angle(math.atan2(dy, dx) - pose[2])

    if abs(e) > 0.35:
        v_follow = 0.0
        w_follow = _clamp(1.5 * e, -0.4, 0.4)
    else:
        v_follow = min(0.3, 0.5 * dist + 0.1)
        w_follow = _clamp(1.5 * e, -0.4, 0.4)

    v_cmd, w_cmd, _ = choose_command(v_follow, w_follow, target_xy)
    return v_cmd, w_cmd, False

# ========================= [END EDIT REGION] =============================== 
```