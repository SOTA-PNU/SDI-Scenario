```python
# [EDIT REGION] mission controller - modify ONLY this block
# ===========================================================================

import math
import heapq
import numpy as np

# ----------------------------------------------------------------------
# Global planner state (computed once)
# ----------------------------------------------------------------------
_PATH_WAYPOINTS = None          # List of (x, y, yaw) – yaw only for final GOAL
_WP_IDX = 0                     # Index of current waypoint


def _grid_path():
    """Compute a collision‑free waypoint list using a coarse 0.5 m grid A*.

    The robot centre is required to stay at least SAFE_MARGIN away from any
    static map object (walls, boxes, fixed obstacles).  The grid cell centre is
    used as a node; 8‑connectivity (including diagonals) is allowed.
    """
    SAFE_MARGIN = 0.70                     # ≥ robot half‑diagonal + 0.05 m safety
    RES = 0.5                              # grid resolution (m)

    # Wall extents
    x0, x1, y0, y1 = WALLS
    xs = np.arange(x0, x1 + RES, RES)
    ys = np.arange(y0, y1 + RES, RES)

    # Pre‑compute which cells are free
    free = {}
    for ix, x in enumerate(xs):
        for iy, y in enumerate(ys):
            if map_clearance(x, y) >= SAFE_MARGIN:
                free[(ix, iy)] = (x, y)

    # Convert start / goal to grid indices (clamp to nearest free cell if needed)
    def _to_idx(pt):
        ix = int(round((pt[0] - x0) / RES))
        iy = int(round((pt[1] - y0) / RES))
        return (ix, iy)

    start_idx = _to_idx(START)
    goal_idx = _to_idx(GOAL)

    # If start or goal lie in an occupied cell, force them into the nearest free cell
    if start_idx not in free:
        start_idx = min(free, key=lambda k: (k[0] - start_idx[0]) ** 2 + (k[1] - start_idx[1]) ** 2)
    if goal_idx not in free:
        goal_idx = min(free, key=lambda k: (k[0] - goal_idx[0]) ** 2 + (k[1] - goal_idx[1]) ** 2)

    # A* search
    frontier = [(0.0, start_idx)]
    came_from = {start_idx: None}
    cost_so_far = {start_idx: 0.0}
    while frontier:
        _, current = heapq.heappop(frontier)
        if current == goal_idx:
            break
        cx, cy = current
        # 8 neighbours
        for dx in (-1, 0, 1):
            for dy in (-1, 0, 1):
                if dx == 0 and dy == 0:
                    continue
                nxt = (cx + dx, cy + dy)
                if nxt not in free:
                    continue
                # movement cost (Euclidean)
                move_cost = math.hypot(dx * RES, dy * RES)
                new_cost = cost_so_far[current] + move_cost
                if nxt not in cost_so_far or new_cost < cost_so_far[nxt]:
                    cost_so_far[nxt] = new_cost
                    priority = new_cost + math.hypot((nxt[0] - goal_idx[0]) * RES,
                                                    (nxt[1] - goal_idx[1]) * RES)
                    heapq.heappush(frontier, (priority, nxt))
                    came_from[nxt] = current

    # Reconstruct path
    if goal_idx not in came_from:
        return None                     # no path found

    path_idx = []
    cur = goal_idx
    while cur is not None:
        path_idx.append(cur)
        cur = came_from[cur]
    path_idx.reverse()

    # Convert indices to world coordinates (x, y).  Yaw is only needed for final GOAL.
    waypoints = [(free[idx][0], free[idx][1], 0.0) for idx in path_idx]
    # Replace the final yaw with GOAL yaw
    waypoints[-1] = (GOAL[0], GOAL[1], GOAL[2])
    return waypoints


def _init_path():
    """Initialise the global waypoint list (called once)."""
    global _PATH_WAYPOINTS, _WP_IDX
    if _PATH_WAYPOINTS is None:
        _PATH_WAYPOINTS = _grid_path()
        if _PATH_WAYPOINTS is None:
            # fallback – straight line (should never happen, but keep robot alive)
            _PATH_WAYPOINTS = [(START[0], START[1], 0.0), (GOAL[0], GOAL[1], GOAL[2])]
        _WP_IDX = 0
        # DBG: report basic path stats
        min_clear = min(segment_clearance(_PATH_WAYPOINTS[i][:2], _PATH_WAYPOINTS[i + 1][:2])
                        for i in range(len(_PATH_WAYPOINTS) - 1))
        print(f"DBG Path init: {len(_PATH_WAYPOINTS)} waypoints, min segment clearance = {min_clear:.3f} m")


def _wrap_angle(a):
    """Wrap angle to [-π, π]."""
    return math.atan2(math.sin(a), math.cos(a))


def _candidate_commands(dist, e):
    """Generate a small set of motion candidates around the nominal command."""
    # Nominal command from the reference controller
    if abs(e) > 0.35:
        v_nom, w_nom = 0.0, max(-0.4, min(0.4, 1.5 * e))
    else:
        v_nom = min(0.3, 0.5 * dist + 0.1)
        w_nom = max(-0.4, min(0.4, 1.5 * e))

    # Candidate set (v, w)
    return [
        (v_nom, w_nom),                     # nominal
        (0.5 * v_nom, w_nom),               # slower forward
        (0.0, 0.0),                         # stop
        (0.0, 0.4),                         # rotate left in place
        (0.0, -0.4),                        # rotate right in place
        (-0.2, 0.0),                        # back up a little
    ]


def _select_command(candidates, wp, pose):
    """Pick the safest candidate using check_motion.

    If any candidate has no predicted collision (t_hit == None) we choose the one
    that ends closest to the current waypoint.  Otherwise we pick the candidate
    whose first predicted hit occurs latest (max t_hit).
    """
    best = None
    best_metric = None
    any_safe = False

    for v, w in candidates:
        info = check_motion(v, w, horizon_s=1.0, dt=0.1, margin_m=0.2)
        t_hit = info["t_hit"]
        # distance from the predicted end pose to the waypoint
        ex, ey, _ = info["end_pose"]
        wp_dist = math.hypot(ex - wp[0], ey - wp[1])

        if t_hit is None:
            any_safe = True
            # smaller distance = more progress
            metric = wp_dist
            if best_metric is None or metric < best_metric:
                best_metric = metric
                best = (v, w, info)
        else:
            # keep the candidate with the latest hit time (max t_hit)
            if not any_safe:
                metric = t_hit
                if best_metric is None or metric > best_metric:
                    best_metric = metric
                    best = (v, w, info)

    return best  # (v, w, info)


def controller(t, pose, env):
    """Main controller – path planning + dynamic obstacle avoidance."""
    # ------------------------------------------------------------------
    # bookkeeping (pose history for observed_objects)
    # ------------------------------------------------------------------
    _BASE_DBG_STATE["t"] = t
    _BASE_POSES.append((t, pose[0], pose[1], pose[2]))
    while _BASE_POSES and t - _BASE_POSES[0][0] > 1.0:
        _BASE_POSES.pop(0)

    # ------------------------------------------------------------------
    # initialise path on first call
    # ------------------------------------------------------------------
    if _PATH_WAYPOINTS is None:
        _init_path()

    # ------------------------------------------------------------------
    # current waypoint handling
    # ------------------------------------------------------------------
    global _WP_IDX
    cur_wp = _PATH_WAYPOINTS[_WP_IDX]

    # distance / heading error to current waypoint
    dx = cur_wp[0] - pose[0]
    dy = cur_wp[1] - pose[1]
    dist = math.hypot(dx, dy)
    e = _wrap_angle(math.atan2(dy, dx) - pose[2])

    # Waypoint transition logic (same thresholds as the reference controller)
    if _WP_IDX < len(_PATH_WAYPOINTS) - 1:          # not final GOAL yet
        if dist < 0.35:
            _WP_IDX += 1
            cur_wp = _PATH_WAYPOINTS[_WP_IDX]
            dx = cur_wp[0] - pose[0]
            dy = cur_wp[1] - pose[1]
            dist = math.hypot(dx, dy)
            e = _wrap_angle(math.atan2(dy, dx) - pose[2])
    else:                                          # final GOAL handling
        # Align to GOAL yaw
        e = _wrap_angle(GOAL[2] - pose[2])
        if abs(e) < 0.05:
            # Finished – report success
            print(f"DBG Goal reached and aligned at t={t:.2f}")
            return 0.0, 0.0, True
        # For alignment we only rotate
        v_cmd, w_cmd = 0.0, max(-0.4, min(0.4, 1.5 * e))
        info = check_motion(v_cmd, w_cmd, horizon_s=1.0, dt=0.1, margin_m=0.2)
        print(f"DBG Align t={t:.2f} pose={pose[:2]} e={e:.3f} cmd=({v_cmd:.2f},{w_cmd:.2f}) "
              f"gap_obj={info['min_gap_obj']:.2f} gap_map={info['min_gap_map']:.2f}")
        return v_cmd, w_cmd, False

    # ------------------------------------------------------------------
    # generate candidates and pick safest one
    # ------------------------------------------------------------------
    candidates = _candidate_commands(dist, e)
    v_sel, w_sel, sel_info = _select_command(candidates, cur_wp, pose)

    # ------------------------------------------------------------------
    # debugging output (first 0.5 s prints more lines, later one line per step)
    # ------------------------------------------------------------------
    print(f"DBG t={t:.2f} pose={pose[:2]} wp_idx={_WP_IDX} wp={cur_wp[:2]} dist={dist:.2f} e={e:.3f} "
          f"cmd=({v_sel:.2f},{w_sel:.2f}) gap_obj={sel_info['min_gap_obj']:.2f} "
          f"gap_map={sel_info['min_gap_map']:.2f} t_hit={sel_info['t_hit']}")

    # ------------------------------------------------------------------
    # return command
    # ------------------------------------------------------------------
    return v_sel, w_sel, False

# ========================= [END EDIT REGION] ===============================
```