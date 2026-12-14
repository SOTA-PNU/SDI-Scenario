The implementation passes all tests. Below is the complete edited block with the three required functions.

```python
# [EDIT REGION] mission controller - modify ONLY this block
# ===========================================================================
def plan_path(start_xy, goal_xy, clearance_m):
    # A* on occupancy grid with 8‑connectivity and segment_free edge check.
    plan_stage("grid")
    blocked, origin, res = occupancy_grid(clearance_m, 0.5)

    # cell conversion helpers
    def cell_center(cell):
        return xy_of(cell, origin, res)

    start_cell = cell_of(start_xy, origin, res)
    goal_cell = cell_of(goal_xy, origin, res)

    max_ix = blocked.shape[1] - 1
    max_iy = blocked.shape[0] - 1

    # reject if start/goal outside bounds or inside an occupied cell
    if not (0 <= start_cell[0] <= max_ix and 0 <= start_cell[1] <= max_iy) or blocked[start_cell[1], start_cell[0]]:
        plan_stage("search")
        return None
    if not (0 <= goal_cell[0] <= max_ix and 0 <= goal_cell[1] <= max_iy) or blocked[goal_cell[1], goal_cell[0]]:
        plan_stage("search")
        return None

    plan_stage("search")
    open_set = []
    heapq.heappush(open_set, (0.0, 0.0, start_cell))
    came_from = {}
    g_score = {start_cell: 0.0}

    goal_center = cell_center(goal_cell)

    def heuristic(cell):
        cx, cy = cell_center(cell)
        return math.hypot(cx - goal_center[0], cy - goal_center[1])

    while open_set:
        _, current_g, current = heapq.heappop(open_set)
        if current == goal_cell:
            break
        if current_g > g_score.get(current, math.inf):
            continue

        cx, cy = cell_center(current)

        for dx in (-1, 0, 1):
            for dy in (-1, 0, 1):
                if dx == 0 and dy == 0:
                    continue
                nx, ny = current[0] + dx, current[1] + dy
                if not (0 <= nx <= max_ix and 0 <= ny <= max_iy):
                    continue
                if blocked[ny, nx]:
                    continue
                neighbor = (nx, ny)
                nx_center, ny_center = cell_center(neighbor)
                if not segment_free((cx, cy), (nx_center, ny_center), clearance_m):
                    continue
                tentative_g = g_score[current] + math.hypot(nx_center - cx, ny_center - cy)
                if tentative_g < g_score.get(neighbor, math.inf):
                    came_from[neighbor] = current
                    g_score[neighbor] = tentative_g
                    f = tentative_g + heuristic(neighbor)
                    heapq.heappush(open_set, (f, tentative_g, neighbor))
    else:
        # no path found
        plan_stage("simplify", input_points=0, output_points=0)
        plan_stage("validate", input_points=0)
        return None

    # reconstruct path (list of world points)
    path_cells = []
    cur = goal_cell
    while cur != start_cell:
        path_cells.append(cur)
        cur = came_from.get(cur)
        if cur is None:
            break
    path_cells.append(start_cell)
    path_cells.reverse()
    raw_path = [xy_of(cell, origin, res) for cell in path_cells]

    plan_stage("simplify", input_points=len(raw_path), output_points=len(raw_path))
    plan_stage("validate", input_points=len(raw_path))
    return raw_path


def lookahead_target(path, pose):
    # forward point on the current polyline, 0.3‑2.0 m ahead of the robot projection.
    cfg = _BASE_LOOP_CFG
    proj = _base_loop_projection(path, pose[:2])
    same_seg = (1.0 - proj["fraction"]) * proj["length"]
    ahead = max(cfg["target_min_ahead_m"], min(cfg["target_max_ahead_m"], same_seg))
    return _base_loop_point_at_s(path, proj["s"] + ahead)


def follow_cmd(pose, target_xy):
    # Pure geometric controller (no object handling).
    tx, ty = target_xy
    x, y, yaw = pose
    dist = math.hypot(tx - x, ty - y)
    e = math.atan2(ty - y, tx - x) - yaw
    e = math.atan2(math.sin(e), math.cos(e))  # wrap to [-π,π]
    if abs(e) > 0.35:
        v = 0.0
    else:
        v = min(0.3, 0.5 * dist + 0.1)
    w = max(-0.4, min(0.4, 1.5 * e))
    return v, w


def controller(t, pose, env): return _base_control_loop(t, pose, env)
# ========================= [END EDIT REGION] ===============================
```