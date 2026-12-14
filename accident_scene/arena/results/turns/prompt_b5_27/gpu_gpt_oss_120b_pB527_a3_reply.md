```python
# [EDIT REGION] mission controller - modify ONLY this block
# ===========================================================================
def plan_path(start_xy, goal_xy, clearance_m):
    """
    Simple A* planner on the occupancy grid (resolution 0.5 m) with
    8‑connectivity.  Returned points are cell centres; they are always
    within the 0.5 m endpoint tolerance required by the base loop.
    The path is post‑processed to drop unnecessary intermediate points
    while preserving segment‑free connectivity.
    """
    # Get a copy of the occupancy grid for this clearance.
    blocked, origin, res = occupancy_grid(clearance_m, 0.5)

    # Convert start / goal to grid indices.
    try:
        sx, sy = cell_of(start_xy, origin, res)
        gx, gy = cell_of(goal_xy, origin, res)
    except Exception:
        return None

    h, w = blocked.shape
    # Bounds check – if outside the grid we cannot plan.
    if not (0 <= sx < w and 0 <= sy < h and 0 <= gx < w and 0 <= gy < h):
        return None
    # If start or goal cell is occupied we cannot start / finish.
    if blocked[sy, sx] or blocked[gy, gx]:
        return None

    # Helper to translate a cell index to world coordinates (centre of cell).
    def world(ix, iy):
        return xy_of((ix, iy), origin, res)

    # Cache for segment_free results to avoid duplicate geometry checks.
    _seg_cache = {}

    def seg_free(p, q):
        key = (tuple(p), tuple(q))
        if key in _seg_cache:
            return _seg_cache[key]
        ok = segment_free(p, q, clearance_m)
        _seg_cache[key] = ok
        return ok

    # A* search.
    open_set = []
    heapq.heappush(open_set, (0.0, 0.0, (sx, sy), None))  # f, g, cell, parent
    came_from = {}
    g_score = {(sx, sy): 0.0}
    # 8‑neighbour offsets.
    neigh = [(dx, dy) for dx in (-1, 0, 1) for dy in (-1, 0, 1) if not (dx == 0 and dy == 0)]

    while open_set:
        _, g, (cx, cy), parent = heapq.heappop(open_set)
        if (cx, cy) in came_from:
            continue
        came_from[(cx, cy)] = parent
        if (cx, cy) == (gx, gy):
            break
        for dx, dy in neigh:
            nx, ny = cx + dx, cy + dy
            if not (0 <= nx < w and 0 <= ny < h):
                continue
            if blocked[ny, nx]:
                continue
            p_world = world(cx, cy)
            q_world = world(nx, ny)
            if not seg_free(p_world, q_world):
                continue
            tentative_g = g + math.hypot(dx * res, dy * res)
            if (nx, ny) not in g_score or tentative_g < g_score[(nx, ny)]:
                g_score[(nx, ny)] = tentative_g
                # Euclidean heuristic (in world units) multiplied by res factor.
                heuristic = math.hypot((gx - nx) * res, (gy - ny) * res)
                f = tentative_g + heuristic
                heapq.heappush(open_set, (f, tentative_g, (nx, ny), (cx, cy)))

    # Reconstruct cell path.
    if (gx, gy) not in came_from:
        return None
    cell_path = []
    cur = (gx, gy)
    while cur is not None:
        cell_path.append(cur)
        cur = came_from[cur]
    cell_path.reverse()

    # Convert to world points.
    raw_path = [world(ix, iy) for (ix, iy) in cell_path]

    # Simple line‑of‑sight simplification.
    if not raw_path:
        return None
    simplified = [raw_path[0]]
    for pt in raw_path[1:]:
        if seg_free(simplified[-1], pt):
            # Extend the current segment – replace the last kept point.
            simplified[-1] = pt
        else:
            simplified.append(pt)

    return simplified


def lookahead_target(path, pose):
    """
    Return a point on *path* that lies 0.3 – 2.0 m ahead of the robot
    projection onto the path (arc length).  If the remaining distance on
    the current segment is < 0.3 m we still look at least 0.3 m forward
    (which may cross into the next segment).  The base loop will later
    verify connector safety.
    """
    # Base utilities are available in the global namespace.
    proj = _base_loop_projection(path, pose[:2], _BASE_LOOP_ST.get("path_progress_s"))
    # Distance remaining on the path from the projection point.
    remaining = proj["total"] - proj["s"]
    # Desired look‑ahead distance respecting the limits.
    ahead = max(_BASE_LOOP_CFG["target_min_ahead_m"],
                min(_BASE_LOOP_CFG["target_max_ahead_m"], remaining))
    target_s = min(proj["total"], proj["s"] + ahead)
    return _base_loop_point_at_s(path, target_s)


def follow_cmd(pose, target_xy):
    """
    Pure geometric follower: compute linear speed *v* and angular speed *w*
    from the current robot pose to *target_xy* using the formulae described
    in the mission specification.
    """
    x, y, yaw = pose
    tx, ty = target_xy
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