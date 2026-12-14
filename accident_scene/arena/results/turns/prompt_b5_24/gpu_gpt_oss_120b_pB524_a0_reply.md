# [EDIT REGION] mission controller - modify ONLY this block
# ===========================================================================
def plan_path(start_xy, goal_xy, clearance_m):
    """Simple deterministic grid A* planner.
    Returns a list of (x, y) points (world coordinates) that connect start to goal.
    The planner works on a uniform square grid (resolution 0.2 m) covering the whole
    arena defined by WALLS. Cells are free if the centre has at least ``clearance_m``
    distance to any map obstacle (including walls). 8‑connected neighbours are used
    and the Euclidean distance heuristic guarantees optimality on this grid.
    The function never mutates global state and raises no exceptions — on failure
    it returns an empty list so that ``validate_plan`` will reject the attempt.
    """
    import math, heapq
    RES = 0.2                     # grid cell size (meters)
    wx0, wx1, wy0, wy1 = WALLS
    margin = 0.5                  # keep a small margin from the outer walls
    min_x = wx0 + margin
    max_x = wx1 - margin
    min_y = wy0 + margin
    max_y = wy1 - margin

    def to_idx(pt):
        ix = int(math.floor((pt[0] - min_x) / RES))
        iy = int(math.floor((pt[1] - min_y) / RES))
        return ix, iy

    def to_world(ix, iy):
        return (min_x + (ix + 0.5) * RES, min_y + (iy + 0.5) * RES)

    nx = max(0, int(math.ceil((max_x - min_x) / RES)))
    ny = max(0, int(math.ceil((max_y - min_y) / RES)))
    free = [[False] * ny for _ in range(nx)]
    for ix in range(nx):
        for iy in range(ny):
            cx, cy = to_world(ix, iy)
            if map_clearance(cx, cy) >= clearance_m:
                free[ix][iy] = True

    start_ix, start_iy = to_idx(start_xy)
    goal_ix, goal_iy = to_idx(goal_xy)

    if not (0 <= start_ix < nx and 0 <= start_iy < ny and
            0 <= goal_ix < nx and 0 <= goal_iy < ny):
        return []

    open_heap = []
    heapq.heappush(open_heap, (0.0, 0.0, (start_ix, start_iy), None))
    came_from = {}
    g_score = {(start_ix, start_iy): 0.0}
    neigh_offsets = [(-1, -1), (-1, 0), (-1, 1),
                     (0, -1), (0, 1),
                     (1, -1), (1, 0), (1, 1)]

    while open_heap:
        f, g, (ix, iy), parent = heapq.heappop(open_heap)
        if (ix, iy) in came_from:
            continue
        came_from[(ix, iy)] = parent
        if (ix, iy) == (goal_ix, goal_iy):
            break
        for dx, dy in neigh_offsets:
            nx_ix, ny_iy = ix + dx, iy + dy
            if not (0 <= nx_ix < nx and 0 <= ny_iy < ny):
                continue
            if not free[nx_ix][ny_iy]:
                continue
            p1 = to_world(ix, iy)
            p2 = to_world(nx_ix, ny_iy)
            if segment_clearance(p1, p2) < clearance_m:
                continue
            step_cost = math.hypot(dx * RES, dy * RES)
            tentative_g = g + step_cost
            if tentative_g < g_score.get((nx_ix, ny_iy), math.inf):
                g_score[(nx_ix, ny_iy)] = tentative_g
                gx, gy = to_world(goal_ix, goal_iy)
                h = math.hypot(gx - p2[0], gy - p2[1])
                heapq.heappush(open_heap, (tentative_g + h, tentative_g,
                                          (nx_ix, ny_iy), (ix, iy)))
    else:
        return []   # no path found

    # reconstruct path
    path_cells = []
    cur = (goal_ix, goal_iy)
    while cur is not None:
        path_cells.append(cur)
        cur = came_from.get(cur)
    path_cells.reverse()
    return [to_world(ix, iy) for ix, iy in path_cells]

def lookahead_target(path, pose):
    """Return a point on *path* that lies 0.3–2.0 m ahead of the robot's
    projection onto the path.  Mirrors the base's forward‑target logic.
    """
    cfg = _BASE_LOOP_CFG
    proj = _base_loop_projection(path, pose[:2])
    same_seg_len = (1.0 - proj["fraction"]) * proj["length"]
    ahead = max(cfg["target_min_ahead_m"],
                min(cfg["target_max_ahead_m"], same_seg_len))
    return _base_loop_point_at_s(path, proj["s"] + ahead)

def follow_cmd(pose, target_xy):
    """Pure‑pursuit controller returning (v, w) per the specification."""
    import math
    x, y, yaw = pose
    tx, ty = target_xy
    dx, dy = tx - x, ty - y
    dist = math.hypot(dx, dy)
    error = math.atan2(dy, dx) - yaw
    error = math.atan2(math.sin(error), math.cos(error))
    if abs(error) > 0.35:
        v = 0.0
    else:
        v = min(0.3, 0.5 * dist + 0.1)
    w = max(-0.4, min(0.4, 1.5 * error))
    return v, w

def controller(t, pose, env):
    return _base_control_loop(t, pose, env)
# ========================= [END EDIT REGION] ===============================