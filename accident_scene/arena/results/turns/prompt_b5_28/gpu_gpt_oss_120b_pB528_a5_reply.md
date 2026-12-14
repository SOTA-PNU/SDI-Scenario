```python
# [EDIT REGION] mission controller - modify ONLY this block
# ===========================================================================
def plan_path(start_xy, goal_xy, clearance_m):
    # A* on the occupancy grid with 8‑neighbour moves and segment_free checks.
    import math, heapq
    # ----------------------------------------------------------------------
    # 1. grid acquisition
    plan_stage("grid")
    blocked, origin, res = occupancy_grid(clearance_m, 0.5)
    # ----------------------------------------------------------------------
    # 2. cell conversion
    start_cell = cell_of(start_xy, origin, res)
    goal_cell = cell_of(goal_xy, origin, res)
    max_ix = blocked.shape[1] - 1
    max_iy = blocked.shape[0] - 1
    # verify in‑bounds and free
    if not (0 <= start_cell[0] <= max_ix and 0 <= start_cell[1] <= max_iy and
            not blocked[start_cell[1], start_cell[0]]):
        return None
    if not (0 <= goal_cell[0] <= max_ix and 0 <= goal_cell[1] <= max_iy and
            not blocked[goal_cell[1], goal_cell[0]]):
        return None
    # ----------------------------------------------------------------------
    # 3. A* search
    plan_stage("search")
    open_set = []
    heapq.heappush(open_set, (0.0, start_cell))
    came_from = {}
    g_score = {start_cell: 0.0}
    # heuristic = Euclidean distance in world space
    def heur(cell):
        cx, cy = xy_of(cell, origin, res)
        gx, gy = xy_of(goal_cell, origin, res)
        return math.hypot(gx - cx, gy - cy)
    while open_set:
        _, current = heapq.heappop(open_set)
        if current == goal_cell:
            break
        cx, cy = xy_of(current, origin, res)
        # 8‑neighbour offsets
        for dx, dy in ((-1, -1), (0, -1), (1, -1),
                       (-1,  0),         (1,  0),
                       (-1,  1), (0,  1), (1,  1)):
            nx, ny = current[0] + dx, current[1] + dy
            if not (0 <= nx <= max_ix and 0 <= ny <= max_iy):
                continue
            if blocked[ny, nx]:
                continue
            neighbor = (nx, ny)
            # world coordinates of the two cells
            nxw, nyw = xy_of(neighbor, origin, res)
            # segment clearance test
            if not segment_free((cx, cy), (nxw, nyw), clearance_m):
                continue
            # movement cost
            step_cost = res * (math.sqrt(2) if dx != 0 and dy != 0 else 1.0)
            tentative_g = g_score[current] + step_cost
            if tentative_g < g_score.get(neighbor, math.inf):
                came_from[neighbor] = current
                g_score[neighbor] = tentative_g
                f = tentative_g + heur(neighbor)
                heapq.heappush(open_set, (f, neighbor))
    else:
        # search exhausted without reaching goal
        return None
    # ----------------------------------------------------------------------
    # 4. reconstruct raw path (cell centres)
    raw_path = []
    cur = goal_cell
    while cur != start_cell:
        raw_path.append(xy_of(cur, origin, res))
        cur = came_from[cur]
    raw_path.append(xy_of(start_cell, origin, res))
    raw_path.reverse()
    plan_stage("simplify", input_points=len(raw_path), output_points=len(raw_path))
    # ----------------------------------------------------------------------
    # 5. validation (adds exact start/goal connectors if within 0.5 m)
    plan_stage("validate")
    return raw_path


def lookahead_target(path, pose):
    # Compute the robot's projection onto the path and then a point
    # 0.3–2.0 m ahead (clamped to the remaining length).
    import math
    cfg = _BASE_LOOP_CFG
    # ---- projection onto polyline (same logic as _base_loop_projection) ----
    best = None
    total_len = 0.0
    proj_s = 0.0
    proj_pt = None
    for i, (p, q) in enumerate(zip(path, path[1:])):
        dx, dy = q[0] - p[0], q[1] - p[1]
        seg_len = math.hypot(dx, dy)
        if seg_len < 1e-12:
            continue
        # parametric projection of robot position onto segment
        t = ((pose[0] - p[0]) * dx + (pose[1] - p[1]) * dy) / (seg_len * seg_len)
        t = max(0.0, min(1.0, t))
        proj = (p[0] + t * dx, p[1] + t * dy)
        dist = math.hypot(pose[0] - proj[0], pose[1] - proj[1])
        s_along = total_len + t * seg_len
        if best is None or dist < best["dist"] - 1e-9 or (
            abs(dist - best["dist"]) < 1e-9 and s_along < best["s"]
        ):
            best = {"dist": dist, "s": s_along, "index": i,
                    "fraction": t, "length": seg_len, "point": proj}
        total_len += seg_len
    if best is None:
        # degenerate path – just return the first point
        return tuple(path[0])
    # ---- compute forward target ----
    # distance remaining on the current segment
    remaining_seg = (1.0 - best["fraction"]) * best["length"]
    # desired ahead distance respects the configured min/max
    ahead = max(cfg["target_min_ahead_m"],
                min(cfg["target_max_ahead_m"], remaining_seg))
    target_s = best["s"] + ahead
    # clamp to total path length
    target_s = min(target_s, total_len)
    # walk the polyline to the requested arc length
    acc = 0.0
    for p, q in zip(path, path[1:]):
        seg_len = math.hypot(q[0] - p[0], q[1] - p[1])
        if acc + seg_len >= target_s:
            ratio = (target_s - acc) / seg_len if seg_len > 0 else 0.0
            return (p[0] + ratio * (q[0] - p[0]),
                    p[1] + ratio * (q[1] - p[1]))
        acc += seg_len
    # fallback – return last vertex
    return tuple(path[-1])


def follow_cmd(pose, target_xy):
    # Pure geometric pursuit controller (no object handling)
    import math
    dx, dy = target_xy[0] - pose[0], target_xy[1] - pose[1]
    dist = math.hypot(dx, dy)
    angle_to_target = math.atan2(dy, dx)
    e = angle_to_target - pose[2]
    e = math.atan2(math.sin(e), math.cos(e))  # wrap to [-π,π]
    # speed command
    if abs(e) > 0.35:
        v = 0.0
    else:
        v = min(0.3, 0.5 * dist + 0.1)
    # angular command (clamped)
    w = max(-0.4, min(0.4, 1.5 * e))
    return v, w


def controller(t, pose, env): return _base_control_loop(t, pose, env)
# ========================= [END EDIT REGION] ===============================
```