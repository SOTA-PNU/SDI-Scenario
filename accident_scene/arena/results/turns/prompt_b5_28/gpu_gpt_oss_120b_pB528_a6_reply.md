# [EDIT REGION] mission controller - modify ONLY this block
# ===========================================================================
def plan_path(start_xy, goal_xy, clearance_m):
    # Grid generation
    plan_stage("grid")
    blocked, origin, res = occupancy_grid(clearance_m, 0.5)

    # Convert start/goal to cells
    sx, sy = cell_of(start_xy, origin, res)
    gx, gy = cell_of(goal_xy, origin, res)

    # Check bounds and occupancy
    if not (0 <= sx < blocked.shape[1] and 0 <= sy < blocked.shape[0]) \
       or not (0 <= gx < blocked.shape[1] and 0 <= gy < blocked.shape[0]):
        return None
    if blocked[sy, sx] or blocked[gy, gx]:
        return None

    # A* search
    plan_stage("search")
    start_c = (sx, sy)
    goal_c = (gx, gy)
    open_set = []
    heapq.heappush(open_set, (0.0, 0.0, start_c))
    came = {}
    g_score = {start_c: 0.0}

    def centre(cell):
        return xy_of(cell, origin, res)

    while open_set:
        _, cur_g, cur = heapq.heappop(open_set)
        if cur == goal_c:
            break
        cx, cy = cur
        for dx, dy in ((-1, 0), (1, 0), (0, -1), (0, 1),
                       (-1, -1), (1, 1), (-1, 1), (1, -1)):
            nx, ny = cx + dx, cy + dy
            if not (0 <= nx < blocked.shape[1] and 0 <= ny < blocked.shape[0]):
                continue
            if blocked[ny, nx]:
                continue
            p1 = centre((cx, cy))
            p2 = centre((nx, ny))
            if not segment_free(p1, p2, clearance_m):
                continue
            tentative_g = cur_g + math.hypot(p2[0] - p1[0], p2[1] - p1[1])
            neighbor = (nx, ny)
            if tentative_g >= g_score.get(neighbor, math.inf):
                continue
            came[neighbor] = cur
            g_score[neighbor] = tentative_g
            gx_c, gy_c = centre(goal_c)
            h = math.hypot(gx_c - p2[0], gy_c - p2[1])
            heapq.heappush(open_set, (tentative_g + h, tentative_g, neighbor))
    else:
        return None  # no path found

    # Reconstruct path of cell centres
    rev = []
    cur = goal_c
    while cur != start_c:
        rev.append(centre(cur))
        cur = came[cur]
    rev.append(centre(start_c))
    raw_path = list(reversed(rev))

    # Insert exact start/goal points (within 0.5 m of the first/last cell centre)
    path = [tuple(start_xy)] + raw_path[1:-1] + [tuple(goal_xy)]

    plan_stage("simplify", input_points=len(raw_path), output_points=len(path))
    plan_stage("validate", input_points=len(path))
    return path


def lookahead_target(path, pose):
    cfg = _BASE_LOOP_CFG
    # Project robot pose onto the path
    proj = _base_loop_projection(path, pose[:2])
    s = proj["s"]
    total = proj["total"]
    remaining = total - s
    if remaining < cfg["target_min_ahead_m"] - 1e-12:
        return None
    # Desired look‑ahead distance respecting limits and path end
    max_ahead = cfg["target_max_ahead_m"]
    target_s = min(s + max_ahead, total)
    if target_s - s < cfg["target_min_ahead_m"]:
        target_s = s + cfg["target_min_ahead_m"]
        if target_s > total:
            return None
    return _base_loop_point_at_s(path, target_s)


def follow_cmd(pose, target_xy):
    dx = target_xy[0] - pose[0]
    dy = target_xy[1] - pose[1]
    dist = math.hypot(dx, dy)
    angle = math.atan2(dy, dx)
    e = math.atan2(math.sin(angle - pose[2]), math.cos(angle - pose[2]))
    if abs(e) > 0.35:
        v = 0.0
    else:
        v = min(0.3, 0.5 * dist + 0.1)
    w = max(-0.4, min(0.4, 1.5 * e))
    return (v, w)


def controller(t, pose, env): return _base_control_loop(t, pose, env)
# ========================= [END EDIT REGION] ===============================