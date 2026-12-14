# [EDIT REGION] mission controller - modify ONLY this block
# ===========================================================================

import math
import heapq

# Global state
_GLOBAL_PATH = None          # List of (x, y) waypoints from START to GOAL
_PATH_IDX = 0                # Index of next waypoint to head to
_BLOCK_START = None          # Time when map blockage started

# ----------------------------------------------------------------------
def _clamp(val, lo, hi):
    return max(lo, min(hi, val))

# ----------------------------------------------------------------------
def _grid_neighbors(ix, iy):
    """8‑connectivity, deterministic order."""
    dirs = [(0, 1), (1, 1), (1, 0), (1, -1),
            (0, -1), (-1, -1), (-1, 0), (-1, 1)]
    for dx, dy in dirs:
        yield ix + dx, iy + dy

# ----------------------------------------------------------------------
def _grid_from_world(x, y, step, origin):
    ox, oy = origin
    return int(round((x - ox) / step)), int(round((y - oy) / step))

def _world_from_grid(ix, iy, step, origin):
    ox, oy = origin
    return ox + ix * step, oy + iy * step

# ----------------------------------------------------------------------
def _a_star(start, goal, step, clearance):
    """
    Deterministic A* on a square grid.
    start, goal – world (x, y)
    step – grid resolution (m)
    clearance – required map_clearance (center distance) for a cell and
                for the straight segment to each neighbour.
    Returns a list of world points or None.
    """
    ox, oy = start                     # use start as grid origin
    wx0, wx1, wy0, wy1 = WALLS
    min_ix, min_iy = _grid_from_world(wx0, wy0, step, (ox, oy))
    max_ix, max_iy = _grid_from_world(wx1, wy1, step, (ox, oy))

    start_ix, start_iy = 0, 0
    goal_ix, goal_iy = _grid_from_world(goal[0], goal[1], step, (ox, oy))

    open_heap = []
    heapq.heappush(open_heap, (0.0, 0, (start_ix, start_iy)))
    came_from = {}
    g_score = {(start_ix, start_iy): 0.0}
    counter = 0

    while open_heap:
        _, _, current = heapq.heappop(open_heap)
        if current == (goal_ix, goal_iy):
            # reconstruct
            path = []
            cur = current
            while cur != (start_ix, start_iy):
                path.append(_world_from_grid(cur[0], cur[1], step, (ox, oy)))
                cur = came_from[cur]
            path.append(start)
            path.reverse()
            return path

        cx, cy = current
        for nx, ny in _grid_neighbors(cx, cy):
            if not (min_ix <= nx <= max_ix and min_iy <= ny <= max_iy):
                continue
            wx, wy = _world_from_grid(nx, ny, step, (ox, oy))

            # cell clearance
            if map_clearance(wx, wy) < clearance:
                continue
            # segment clearance from current to neighbour
            if segment_clearance((cx * step + ox, cy * step + oy), (wx, wy)) < clearance:
                continue

            tentative_g = g_score[current] + step * math.hypot(nx - cx, ny - cy)
            neighbor = (nx, ny)
            if tentative_g < g_score.get(neighbor, math.inf):
                came_from[neighbor] = current
                g_score[neighbor] = tentative_g
                f = tentative_g + math.hypot(goal_ix - nx, goal_iy - ny)
                heapq.heappush(open_heap, (f, counter, neighbor))
                counter += 1
    return None

# ----------------------------------------------------------------------
def _simplify_path(path, clearance):
    """
    Line‑of‑sight simplification: keep a point only when the straight
    segment from the current anchor to the next point would violate the
    required clearance.
    """
    if not path:
        return []
    simplified = [path[0]]
    anchor = path[0]
    for pt in path[1:]:
        if segment_clearance(anchor, pt) >= clearance:
            # can skip this point
            continue
        simplified.append(pt)
        anchor = pt
    if simplified[-1] != path[-1]:
        simplified.append(path[-1])
    return simplified

# ----------------------------------------------------------------------
def _plan_path():
    """
    Try a few clearance values, compute an A* path and verify it with
    check_path. The first successful path is stored in _GLOBAL_PATH.
    """
    global _GLOBAL_PATH, _PATH_IDX
    step = 0.2                     # grid resolution
    # try increasingly generous clearances
    for clearance in (0.5, 0.6, 0.7, 0.8, 0.9, 1.0):
        raw = _a_star(START[:2], GOAL[:2], step, clearance)
        if raw is None:
            continue
        simple = _simplify_path(raw, clearance)
        # verify with the map‑clearance test (margin 0.25 corresponds to
        # required centre distance 0.5 m)
        chk = check_path(simple, margin_m=0.25)
        if chk["first_bad_segment"] is None and chk["min_gap_map"] >= 0.25:
            _GLOBAL_PATH = simple
            _PATH_IDX = 0
            print(f"DBG path planned with clearance {clearance:.2f}, "
                  f"{len(simple)} points, min_gap_map={chk['min_gap_map']:.2f}")
            return True
    # fallback – no safe path found
    print("DBG path planning failed – no safe corridor")
    return False

# ----------------------------------------------------------------------
def _advance_index(pose):
    global _PATH_IDX
    if _GLOBAL_PATH is None:
        return
    while _PATH_IDX < len(_GLOBAL_PATH) - 1:
        wx, wy = _GLOBAL_PATH[_PATH_IDX]
        if math.hypot(pose[0] - wx, pose[1] - wy) < 0.2:
            _PATH_IDX += 1
        else:
            break

# ----------------------------------------------------------------------
def controller(t, pose, env):
    """
    Main controller:
    * plan a safe path once (or re‑plan if blocked for >10 s)
    * follow the next waypoint with the standard follow logic
    * use choose_command for safety / obstacle avoidance
    """
    global _GLOBAL_PATH, _PATH_IDX, _BLOCK_START
    _BASE_DBG_STATE["t"] = t

    if _GLOBAL_PATH is None:
        if not _plan_path():
            return 0.0, 0.0, False

    _advance_index(pose)
    target_xy = _GLOBAL_PATH[_PATH_IDX]

    # ------------------------------------------------------------------
    # Goal alignment / stop handling
    d_goal = math.hypot(GOAL[0] - pose[0], GOAL[1] - pose[1])
    e_yaw = math.atan2(math.sin(GOAL[2] - pose[2]),
                       math.cos(GOAL[2] - pose[2]))
    if d_goal <= 0.5:
        if abs(e_yaw) > 0.15:
            v, w, _ = choose_command(0.0,
                                     _clamp(1.5 * e_yaw, -0.4, 0.4),
                                     GOAL[:2])
            return v, w, False
        else:
            v, w, _ = choose_command(0.0, 0.0, GOAL[:2])
            done = (abs(v) < 1e-6 and abs(w) < 1e-6)
            return v, w, done

    # ------------------------------------------------------------------
    # Follow the current waypoint
    dx = target_xy[0] - pose[0]
    dy = target_xy[1] - pose[1]
    dist = math.hypot(dx, dy)
    angle_to_target = math.atan2(dy, dx)
    e = math.atan2(math.sin(angle_to_target - pose[2]),
                   math.cos(angle_to_target - pose[2]))

    if abs(e) > 0.35:
        v_follow = 0.0
        w_follow = _clamp(1.5 * e, -0.4, 0.4)
    else:
        v_follow = min(0.3, 0.5 * dist + 0.1)
        w_follow = _clamp(1.5 * e, -0.4, 0.4)

    v_cmd, w_cmd, info = choose_command(v_follow, w_follow, target_xy)

    # ------------------------------------------------------------------
    # Re‑plan if the map blocks us for >10 s (stop chosen because of map)
    blocked = (info.get('chosen') == 'stop' and
               info['candidates']['follow']['t_hit_map'] is not None)
    if blocked:
        if _BLOCK_START is None:
            _BLOCK_START = t
        elif t - _BLOCK_START > 10.0:
            print("DBG replanning after prolonged blockage")
            _plan_path()
            _BLOCK_START = None
    else:
        _BLOCK_START = None

    return v_cmd, w_cmd, False

# ========================= [END EDIT REGION] ===============================