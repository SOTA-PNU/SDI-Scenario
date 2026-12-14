```python
# [EDIT REGION] mission controller - modify ONLY this block
# ===========================================================================

import math
import heapq
import numpy as np

# ---------- helper utilities ----------
def _wrap_angle(a):
    """wrap to [-pi, pi]"""
    return math.atan2(math.sin(a), math.cos(a))

def _clamp(v, lo, hi):
    return max(lo, min(hi, v))

# ---------- global state ----------
_PATH_WAYPOINTS = None          # list of (x, y) waypoints from start to goal
_WP_INDEX = 0                   # index of the next waypoint to head for
_BLOCK_START = None             # time when a continuous stop began
_REPLAN_MARGIN = 0.5            # required clearance for path planning (m)

# ---------- A* path planning ----------
def _plan_path(start_xy, goal_xy, clearance):
    """grid A* that returns a list of (x, y) points from start to goal.
    The path respects a minimum map clearance `clearance` (distance from any
    static map object, not subtracting robot half‑width)."""
    # grid resolution (deterministic)
    RES = 0.2
    wx0, wx1, wy0, wy1 = WALLS

    # helper: convert world coord to grid index
    def _to_idx(x, y):
        ix = int(round((x - wx0) / RES))
        iy = int(round((y - wy0) / RES))
        return ix, iy

    # helper: convert grid index to world centre
    def _to_world(ix, iy):
        return wx0 + ix * RES, wy0 + iy * RES

    # check if a cell is free (clearance from map >= required)
    def _cell_free(ix, iy):
        x, y = _to_world(ix, iy)
        return map_clearance(x, y) >= clearance

    sx, sy = start_xy
    gx, gy = goal_xy
    s_ix, s_iy = _to_idx(sx, sy)
    g_ix, g_iy = _to_idx(gx, gy)

    # early exit if start/goal inside obstacle
    if not _cell_free(s_ix, s_iy) or not _cell_free(g_ix, g_iy):
        return None

    # neighbor offsets (deterministic order)
    NEIGH = [(1, 0, 1.0), (-1, 0, 1.0), (0, 1, 1.0), (0, -1, 1.0),
             (1, 1, math.sqrt(2)), (-1, -1, math.sqrt(2)),
             (1, -1, math.sqrt(2)), (-1, 1, math.sqrt(2))]

    open_set = []
    heapq.heappush(open_set, (0.0, 0.0, (s_ix, s_iy), None))
    came_from = {}
    g_score = {(s_ix, s_iy): 0.0}
    closed = set()

    while open_set:
        _, cur_g, (cx, cy), parent = heapq.heappop(open_set)
        if (cx, cy) in closed:
            continue
        came_from[(cx, cy)] = parent
        if (cx, cy) == (g_ix, g_iy):
            # reconstruct
            path_idx = []
            node = (cx, cy)
            while node is not None:
                path_idx.append(node)
                node = came_from[node]
            path_idx.reverse()
            return [_to_world(ix, iy) for ix, iy in path_idx]

        closed.add((cx, cy))

        for dx, dy, cost in NEIGH:
            nx, ny = cx + dx, cy + dy
            if not (wx0 <= wx0 + nx * RES <= wx1 and wy0 <= wy0 + ny * RES <= wy1):
                continue
            if not _cell_free(nx, ny):
                continue
            tentative_g = cur_g + cost
            if (nx, ny) in g_score and tentative_g >= g_score[(nx, ny)]:
                continue
            g_score[(nx, ny)] = tentative_g
            # Euclidean heuristic
            hx = (gx - (wx0 + nx * RES))
            hy = (gy - (wy0 + ny * RES))
            f = tentative_g + math.hypot(hx, hy)
            heapq.heappush(open_set, (f, tentative_g, (nx, ny), (cx, cy)))

    return None  # no path found

# ---------- path simplification ----------
def _simplify_path(raw_pts, min_clearance):
    """Reduce points while each segment respects `min_clearance`."""
    if not raw_pts:
        return []
    simplified = [raw_pts[0]]
    anchor = raw_pts[0]
    i = 1
    while i < len(raw_pts):
        # try to jump to the farthest point that is still safe
        j = len(raw_pts) - 1
        best = None
        while j > i:
            if segment_clearance(anchor, raw_pts[j]) >= min_clearance:
                best = j
                break
            j -= 1
        if best is None:
            # cannot jump, keep the next point as a waypoint
            simplified.append(raw_pts[i])
            anchor = raw_pts[i]
            i += 1
        else:
            # jump directly
            simplified.append(raw_pts[best])
            anchor = raw_pts[best]
            i = best + 1
    return simplified

# ---------- main controller ----------
def controller(t, pose, env):
    """Path‑following controller with dynamic re‑planning."""
    global _PATH_WAYPOINTS, _WP_INDEX, _BLOCK_START, _REPLAN_MARGIN

    # update global pose history (wrapper already does this)
    # (no extra work needed here)

    x, y, yaw = pose

    # ------------------------------------------------------------------
    # 1) (re)plan if we have no path or we have been stuck >10 s
    # ------------------------------------------------------------------
    need_replan = False
    if _PATH_WAYPOINTS is None:
        need_replan = True
    else:
        # detect continuous stop caused by map blockage
        # we look at the last command chosen by choose_command via its info
        # (the wrapper prints DBG lines; we capture via internal logic)
        # The info is not stored globally, so we infer from the stop condition
        # after calling choose_command below.
        pass  # placeholder – actual detection happens after choose_command

    if need_replan:
        start_xy = (x, y)
        goal_xy = (GOAL[0], GOAL[1])
        raw = _plan_path(start_xy, goal_xy, _REPLAN_MARGIN)
        if raw is None:
            # fallback: straight line (should rarely happen)
            raw = [start_xy, goal_xy]
        # simplify while keeping at least 0.5 m clearance from map objects
        _PATH_WAYPOINTS = _simplify_path(raw, min_clearance=_REPLAN_MARGIN)
        # final safety check; if it fails, increase margin and retry once
        check = check_path(_PATH_WAYPOINTS, margin_m=0.25)
        if check["first_bad_segment"] is not None:
            _REPLAN_MARGIN = max(_REPLAN_MARGIN, 0.7)
            raw = _plan_path(start_xy, goal_xy, _REPLAN_MARGIN) or raw
            _PATH_WAYPOINTS = _simplify_path(raw, min_clearance=_REPLAN_MARGIN)
        _WP_INDEX = 0
        _BLOCK_START = None
        # DBG: report path summary (first 0.5 s we can output a few lines)
        print(f"DBG path points={len(_PATH_WAYPOINTS)} margin={_REPLAN_MARGIN:.2f}")

    # ------------------------------------------------------------------
    # 2) advance waypoint index if we are close enough
    # ------------------------------------------------------------------
    while _WP_INDEX < len(_PATH_WAYPOINTS):
        tx, ty = _PATH_WAYPOINTS[_WP_INDEX]
        if math.hypot(tx - x, ty - y) <= 0.35:
            _WP_INDEX += 1
        else:
            break

    # ------------------------------------------------------------------
    # 3) goal handling (alignment & stop)
    # ------------------------------------------------------------------
    d_goal = math.hypot(GOAL[0] - x, GOAL[1] - y)
    e_yaw = _wrap_angle(GOAL[2] - yaw)

    if d_goal <= 0.5:
        # alignment phase
        if abs(e_yaw) > 0.15:
            v, w, info = choose_command(0.0, _clamp(1.5 * e_yaw, -0.4, 0.4), GOAL[:2])
            return v, w, False
        else:
            v, w, info = choose_command(0.0, 0.0, GOAL[:2])
            # only finish when the chooser really stops the robot
            done = (v == 0.0 and w == 0.0)
            return v, w, done

    # ------------------------------------------------------------------
    # 4) normal path‑following towards the next waypoint
    # ------------------------------------------------------------------
    if _WP_INDEX >= len(_PATH_WAYPOINTS):
        # safety fallback – head straight to goal
        target_xy = (GOAL[0], GOAL[1])
    else:
        target_xy = _PATH_WAYPOINTS[_WP_INDEX]

    tx, ty = target_xy
    dist = math.hypot(tx - x, ty - y)
    e = _wrap_angle(math.atan2(ty - y, tx - x) - yaw)

    if abs(e) > 0.35:
        v_follow = 0.0
        w_follow = _clamp(1.5 * e, -0.4, 0.4)
    else:
        v_follow = min(0.3, 0.5 * dist + 0.1)
        w_follow = _clamp(1.5 * e, -0.4, 0.4)

    # ask the base chooser to respect dynamic obstacles
    v, w, info = choose_command(v_follow, w_follow, target_xy)

    # ------------------------------------------------------------------
    # 5) detect prolonged blockage and trigger replanning
    # ------------------------------------------------------------------
    blocked = (
        info.get("chosen") == "stop"
        and v == 0.0 and w == 0.0
        and info["candidates"]["follow"]["t_hit_map"] is not None
    )
    if blocked:
        if _BLOCK_START is None:
            _BLOCK_START = t
        elif t - _BLOCK_START > 10.0:
            # re‑plan with a larger clearance margin
            _REPLAN_MARGIN = max(_REPLAN_MARGIN, 0.7)
            # force re‑plan on next iteration
            _PATH_WAYPOINTS = None
            _BLOCK_START = None
    else:
        _BLOCK_START = None

    return v, w, False

# ========================= [END EDIT REGION] ===============================
```