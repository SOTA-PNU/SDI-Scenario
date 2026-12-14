# [EDIT REGION] mission controller - modify ONLY this block
# ===========================================================================
def plan_path(start_xy, goal_xy, clearance_m):
    """A* path planning on the occupancy grid (0.5 m resolution)."""
    # 1️⃣ grid generation
    plan_stage("grid")
    blocked, origin, res = occupancy_grid(clearance_m, 0.5)

    # 2️⃣ start / goal cells (must be inside and free)
    sx, sy = cell_of(start_xy, origin, res)
    gx, gy = cell_of(goal_xy, origin, res)
    if not (0 <= sx < blocked.shape[1] and 0 <= sy < blocked.shape[0]) or blocked[sy, sx]:
        return None
    if not (0 <= gx < blocked.shape[1] and 0 <= gy < blocked.shape[0]) or blocked[gy, gx]:
        return None

    # 3️⃣ A* search (8‑connected)
    plan_stage("search")
    start = (sx, sy)
    goal = (gx, gy)
    open_set = []
    heapq.heappush(open_set, (0.0, 0.0, start))          # (f, g, cell)
    came_from = {}
    g_score = {start: 0.0}
    closed = set()

    while open_set:
        _, g, current = heapq.heappop(open_set)
        if current in closed:
            continue
        if current == goal:
            break
        closed.add(current)
        cx, cy = current
        for dx in (-1, 0, 1):
            for dy in (-1, 0, 1):
                if dx == 0 and dy == 0:
                    continue
                nx, ny = cx + dx, cy + dy
                if not (0 <= nx < blocked.shape[1] and 0 <= ny < blocked.shape[0]):
                    continue
                if blocked[ny, nx]:
                    continue
                # geometric clearance for the straight edge
                p = xy_of((cx, cy), origin, res)
                q = xy_of((nx, ny), origin, res)
                if not segment_free(p, q, clearance_m):
                    continue
                tentative_g = g + math.hypot(dx, dy) * res
                neighbor = (nx, ny)
                if neighbor in g_score and tentative_g >= g_score[neighbor] - 1e-12:
                    continue
                g_score[neighbor] = tentative_g
                h = math.hypot(gx - nx, gy - ny) * res
                heapq.heappush(open_set, (tentative_g + h, tentative_g, neighbor))
                came_from[neighbor] = current
    else:
        # No path found.
        return None

    # 4️⃣ reconstruct cell path
    path_cells = []
    cur = goal
    while cur != start:
        path_cells.append(cur)
        cur = came_from.get(cur)
        if cur is None:
            return None
    path_cells.append(start)
    path_cells.reverse()

    raw_path = [xy_of(cell, origin, res) for cell in path_cells]

    # 5️⃣ (optional) simplification – we keep the raw polyline.
    plan_stage("simplify", input_points=len(raw_path), output_points=len(raw_path))

    # 6️⃣ final validation – if it fails we return None so the base tries the next clearance.
    validation = validate_plan(raw_path)
    if validation.get("accepted"):
        return validation["path"]
    return None


def lookahead_target(path, pose):
    """Return a point 0.3 – 2.0 m ahead of the robot along *path*."""
    cfg = _BASE_LOOP_CFG
    proj = _base_loop_projection(path, pose[:2])          # nearest point on the polyline
    remaining = proj["total"] - proj["s"]
    if remaining < cfg["target_min_ahead_m"] - 1e-12:
        return None
    # Desired arc distance ahead, clamped to the allowed window.
    ahead = max(cfg["target_min_ahead_m"], min(cfg["target_max_ahead_m"], remaining))
    target_s = proj["s"] + ahead
    target_s = min(target_s, proj["total"])
    if target_s - proj["s"] < cfg["target_min_ahead_m"] - 1e-12:
        return None
    return _base_loop_point_at_s(path, target_s)


def follow_cmd(pose, target_xy):
    """Pure‑pursuit style controller returning (v, w)."""
    dx = target_xy[0] - pose[0]
    dy = target_xy[1] - pose[1]
    dist = math.hypot(dx, dy)
    err = math.atan2(dy, dx) - pose[2]
    err = math.atan2(math.sin(err), math.cos(err))          # wrap to [-π, π]
    if abs(err) > 0.35:
        v = 0.0
    else:
        v = min(0.3, 0.5 * dist + 0.1)
    w = max(-0.4, min(0.4, 1.5 * err))
    return v, w


def controller(t, pose, env): return _base_control_loop(t, pose, env)
# ========================= [END EDIT REGION] ===============================