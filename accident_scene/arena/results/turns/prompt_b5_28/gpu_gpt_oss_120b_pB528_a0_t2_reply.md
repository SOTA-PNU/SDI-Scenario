```python
# [EDIT REGION] mission controller - modify ONLY this block
# ===========================================================================
def plan_path(start_xy, goal_xy, clearance_m):
    # A* on occupancy grid with 8‑connected moves, checking segment_free for each edge.
    import heapq, math
    # Record stage markers for diagnostics.
    plan_stage("grid")
    blocked, origin, res = occupancy_grid(clearance_m, 0.5)
    # Convert start/goal to cells.
    sx, sy = cell_of(start_xy, origin, res)
    gx, gy = cell_of(goal_xy, origin, res)
    # Verify cells are inside bounds.
    def in_bounds(ix, iy):
        return 0 <= ix < blocked.shape[1] and 0 <= iy < blocked.shape[0]
    if not (in_bounds(sx, sy) and in_bounds(gx, gy)):
        return None
    # If start or goal cell is occupied, fail.
    if blocked[sy, sx] or blocked[gy, gx]:
        return None
    # Ensure a clear straight connector from the exact pose to the cell centre.
    start_center = xy_of((sx, sy), origin, res)
    goal_center = xy_of((gx, gy), origin, res)
    if not segment_free(start_xy, start_center, clearance_m):
        return None
    if not segment_free(goal_center, goal_xy, clearance_m):
        return None
    # A* search.
    plan_stage("search")
    start = (sx, sy)
    goal = (gx, gy)
    open_set = []
    heapq.heappush(open_set, (0.0, start))
    came_from = {}
    g_score = {start: 0.0}
    # Pre‑compute neighbour offsets for 8‑connectivity.
    neigh_offsets = [(-1, -1), (0, -1), (1, -1),
                     (-1,  0),          (1,  0),
                     (-1,  1), (0,  1), (1,  1)]
    while open_set:
        _, current = heapq.heappop(open_set)
        if current == goal:
            break
        cx, cy = current
        cur_center = xy_of((cx, cy), origin, res)
        for dx, dy in neigh_offsets:
            nx, ny = cx + dx, cy + dy
            if not in_bounds(nx, ny):
                continue
            if blocked[ny, nx]:
                continue
            neighbor_center = xy_of((nx, ny), origin, res)
            # Verify the geometric edge is free.
            if not segment_free(cur_center, neighbor_center, clearance_m):
                continue
            tentative_g = g_score[current] + math.hypot(neighbor_center[0] - cur_center[0],
                                                        neighbor_center[1] - cur_center[1])
            neighbor = (nx, ny)
            if tentative_g < g_score.get(neighbor, math.inf):
                came_from[neighbor] = current
                g_score[neighbor] = tentative_g
                # Heuristic: Euclidean distance to goal centre.
                goal_center = xy_of(goal, origin, res)
                h = math.hypot(goal_center[0] - neighbor_center[0],
                               goal_center[1] - neighbor_center[1])
                heapq.heappush(open_set, (tentative_g + h, neighbor))
    else:
        # No path found.
        return None
    # Reconstruct cell centre path.
    path_cells = []
    node = goal
    while node != start:
        path_cells.append(node)
        node = came_from[node]
    path_cells.append(start)
    path_cells.reverse()
    raw_path = [xy_of(cell, origin, res) for cell in path_cells]
    # Replace first and last points with the exact start/goal positions.
    if raw_path:
        raw_path[0] = start_xy
        raw_path[-1] = goal_xy
    # Simplification step (optional – we keep the raw polyline).
    plan_stage("simplify", input_points=len(raw_path), output_points=len(raw_path))
    plan_stage("validate")
    return raw_path

def lookahead_target(path, pose):
    # Find the robot projection onto the path and advance 0.3‑2.0 m along the arc.
    import math
    if not path or len(path) < 2:
        return None
    px, py, pyaw = pose
    # Helper to compute nearest point on a segment.
    def segment_projection(p, a, b):
        ax, ay = a
        bx, by = b
        dx, dy = bx - ax, by - ay
        seg_len2 = dx * dx + dy * dy
        if seg_len2 == 0:
            return a, 0.0, 0.0
        t = ((p[0] - ax) * dx + (p[1] - ay) * dy) / seg_len2
        t_clamped = max(0.0, min(1.0, t))
        proj = (ax + t_clamped * dx, ay + t_clamped * dy)
        return proj, t_clamped, math.sqrt(seg_len2)
    # Scan all segments to find the closest projection.
    best = {"dist": math.inf, "s": 0.0, "point": None,
            "seg_idx": 0, "frac": 0.0, "seg_len": 0.0}
    total_len = 0.0
    for i in range(len(path) - 1):
        a, b = path[i], path[i + 1]
        proj, frac, seg_len = segment_projection((px, py), a, b)
        d = math.hypot(proj[0] - px, proj[1] - py)
        if d < best["dist"] - 1e-12:
            best.update(dist=d, s=total_len + frac * seg_len,
                        point=proj, seg_idx=i, frac=frac, seg_len=seg_len)
        total_len += seg_len
    cfg = _BASE_LOOP_CFG
    remaining = total_len - best["s"]
    if remaining < cfg["target_min_ahead_m"] - 1e-12:
        return None
    same_seg_remaining = (1.0 - best["frac"]) * best["seg_len"]
    ahead = max(cfg["target_min_ahead_m"],
                min(cfg["target_max_ahead_m"], same_seg_remaining))
    target_s = best["s"] + ahead
    # Walk the path to the point at arc length target_s.
    acc = 0.0
    for i in range(len(path) - 1):
        a, b = path[i], path[i + 1]
        seg_len = math.hypot(b[0] - a[0], b[1] - a[1])
        if acc + seg_len >= target_s:
            remain = target_s - acc
            if seg_len == 0:
                return a
            ratio = remain / seg_len
            return (a[0] + ratio * (b[0] - a[0]),
                    a[1] + ratio * (b[1] - a[1]))
        acc += seg_len
    return tuple(path[-1])

def follow_cmd(pose, target_xy):
    # Pure geometric controller as described in the mission spec.
    import math
    x, y, yaw = pose
    tx, ty = target_xy
    dist = math.hypot(tx - x, ty - y)
    error = math.atan2(ty - y, tx - x) - yaw
    error = math.atan2(math.sin(error), math.cos(error))  # wrap to [-π,π]
    if abs(error) > 0.35:
        v = 0.0
    else:
        v = min(0.3, 0.5 * dist + 0.1)
    w = max(-0.4, min(0.4, 1.5 * error))
    return v, w

def controller(t, pose, env): return _base_control_loop(t, pose, env)
# ========================= [END EDIT REGION] ===============================
```