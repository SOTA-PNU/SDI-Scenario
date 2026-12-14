# [EDIT REGION] mission controller - modify ONLY this block
# ===========================================================================
import math
import heapq
from collections import deque

# Global state
_path = []            # list of (x, y) waypoints from current pose to GOAL
_path_idx = 0        # index of the next waypoint in _path
_last_replan_t = -1e9
_map_block_start = None  # time when a map‑blockage (stop) started

_GRID_RES = 0.2       # metres, grid resolution for A*
_MIN_CLEARANCE = 0.5  # required centre clearance (map distance) for path segments


def _wrap_angle(a):
    return math.atan2(math.sin(a), math.cos(a))


def _world_to_cell(x, y):
    wx0, _, wy0, _ = WALLS
    ix = int(round((x - wx0) / _GRID_RES))
    iy = int(round((y - wy0) / _GRID_RES))
    return ix, iy


def _cell_to_world(ix, iy):
    wx0, _, wy0, _ = WALLS
    return wx0 + ix * _GRID_RES, wy0 + iy * _GRID_RES


def _cell_clearance(ix, iy):
    x, y = _cell_to_world(ix, iy)
    return map_clearance(x, y)


def _segment_ok(p, q):
    return segment_clearance(p, q) >= _MIN_CLEARANCE


def _neighbors(ix, iy):
    dirs = [(-1, 0), (1, 0), (0, -1), (0, 1),
            (-1, -1), (-1, 1), (1, -1), (1, 1)]
    wx0, wx1, wy0, wy1 = WALLS
    for dx, dy in dirs:
        nx, ny = ix + dx, iy + dy
        x, y = _cell_to_world(nx, ny)
        if not (wx0 <= x <= wx1 and wy0 <= y <= wy1):
            continue
        if _cell_clearance(nx, ny) < _MIN_CLEARANCE:
            continue
        if not _segment_ok(_cell_to_world(ix, iy), (x, y)):
            continue
        yield nx, ny


def _heuristic(ix, iy, goal_ix, goal_iy):
    gx, gy = _cell_to_world(goal_ix, goal_iy)
    x, y = _cell_to_world(ix, iy)
    return math.hypot(gx - x, gy - y)


def _replan_path(t, pose):
    """Plan a clearance‑checked path from the current pose to GOAL."""
    global _path, _path_idx, _last_replan_t

    start_xy = (pose[0], pose[1])
    goal_xy = (GOAL[0], GOAL[1])
    start_ix, start_iy = _world_to_cell(*start_xy)
    goal_ix, goal_iy = _world_to_cell(*goal_xy)

    # Ensure start cell is free – if not, look for a nearby free cell.
    if _cell_clearance(start_ix, start_iy) < _MIN_CLEARANCE:
        found = False
        for nx, ny in _neighbors(start_ix, start_iy):
            if _cell_clearance(nx, ny) >= _MIN_CLEARANCE:
                start_ix, start_iy = nx, ny
                found = True
                break
        if not found:
            _path = []
            _path_idx = 0
            return

    # Goal must be free.
    if _cell_clearance(goal_ix, goal_iy) < _MIN_CLEARANCE:
        _path = []
        _path_idx = 0
        return

    open_set = []
    heapq.heappush(open_set, (0.0, 0.0, (start_ix, start_iy), None))
    came_from = {}
    g_score = {(start_ix, start_iy): 0.0}
    closed = set()

    while open_set:
        _, g, current, parent = heapq.heappop(open_set)
        if current in closed:
            continue
        came_from[current] = parent
        if current == (goal_ix, goal_iy):
            break
        closed.add(current)
        cx, cy = current
        for nx, ny in _neighbors(cx, cy):
            neighbor = (nx, ny)
            if neighbor in closed:
                continue
            tentative_g = g + (math.hypot(nx - cx, ny - cy) * _GRID_RES)
            if tentative_g < g_score.get(neighbor, math.inf):
                g_score[neighbor] = tentative_g
                f = tentative_g + _heuristic(nx, ny, goal_ix, goal_iy)
                heapq.heappush(open_set, (f, tentative_g, neighbor, current))
    else:
        # No path found.
        _path = []
        _path_idx = 0
        return

    # Reconstruct cell path.
    cells = []
    cur = (goal_ix, goal_iy)
    while cur is not None:
        cells.append(cur)
        cur = came_from.get(cur)
    cells.reverse()

    # Convert to world points, prepend current pose.
    points = [(pose[0], pose[1])]
    for ix, iy in cells:
        points.append(_cell_to_world(ix, iy))

    # Simplify: keep farthest reachable points.
    simplified = [points[0]]
    i = 0
    while i < len(points) - 1:
        j = len(points) - 1
        while j > i + 1 and not _segment_ok(points[i], points[j]):
            j -= 1
        simplified.append(points[j])
        i = j

    # Verify with the official path checker.
    chk = check_path(simplified, margin_m=0.25)
    if chk['first_bad_segment'] is not None or chk['min_gap_map'] < 0.25:
        _path = []
        _path_idx = 0
        return

    _path = simplified
    _path_idx = 1          # first waypoint after the current pose
    _last_replan_t = t


def controller(t, pose, env):
    """Follow a clearance‑checked path while handling moving objects via choose_command."""
    global _path, _path_idx, _map_block_start

    _BASE_DBG_STATE["t"] = t
    x, y, yaw = pose

    # ----- Goal alignment / termination -----
    d_goal = math.hypot(GOAL[0] - x, GOAL[1] - y)
    e_yaw = _wrap_angle(GOAL[2] - yaw)

    if d_goal <= 0.5:
        # Inside goal radius.
        if abs(e_yaw) > 0.15:
            # Align orientation.
            v_f, w_f = 0.0, max(-0.4, min(0.4, 1.5 * e_yaw))
            v, w, _ = choose_command(v_f, w_f, GOAL[:2])
            return v, w, False
        else:
            # Request stop at goal.
            v_f, w_f = 0.0, 0.0
            v, w, info = choose_command(v_f, w_f, GOAL[:2])
            done = (abs(v) < 1e-6 and abs(w) < 1e-6)
            return v, w, done

    # ----- Ensure a valid path exists -----
    need_replan = False
    if not _path:
        need_replan = True
    else:
        if _path_idx >= len(_path):
            need_replan = True
        else:
            # If the segment from current pose to the next waypoint is blocked, replan.
            if not _segment_ok((x, y), _path[_path_idx]):
                need_replan = True

    if need_replan:
        _replan_path(t, pose)
        if not _path:
            v, w, _ = choose_command(0.0, 0.0, GOAL[:2])
            return v, w, False

    # ----- Advance waypoint if close enough -----
    while _path_idx < len(_path):
        tx, ty = _path[_path_idx]
        if math.hypot(tx - x, ty - y) <= 0.35:
            _path_idx += 1
        else:
            break

    if _path_idx >= len(_path):
        # Reached end of path – let the goal handling take over next tick.
        v, w, _ = choose_command(0.0, 0.0, GOAL[:2])
        return v, w, False

    # ----- Follow the next waypoint -----
    tx, ty = _path[_path_idx]
    dist = math.hypot(tx - x, ty - y)
    e = _wrap_angle(math.atan2(ty - y, tx - x) - yaw)

    if abs(e) > 0.35:
        v_follow, w_follow = 0.0, max(-0.4, min(0.4, 1.5 * e))
    else:
        v_follow = min(0.3, 0.5 * dist + 0.1)
        w_follow = max(-0.4, min(0.4, 1.5 * e))

    target_xy = (tx, ty)
    v, w, info = choose_command(v_follow, w_follow, target_xy)

    # ----- Detect prolonged map blockage (10 s) and trigger replanning -----
    blocked = (info.get('chosen') == 'stop' and
               info['candidates']['follow']['t_hit_map'] is not None)
    if blocked:
        if _map_block_start is None:
            _map_block_start = t
        elif t - _map_block_start > 10.0:
            _path = []          # force replanning on the next tick
            _map_block_start = None
    else:
        _map_block_start = None

    return v, w, False
# ========================= [END EDIT REGION] ===============================