```python
# [EDIT REGION] mission controller - modify ONLY this block
# ===========================================================================
def plan_path(start_xy, goal_xy, clearance_m):
    """
    A* on the occupancy grid (resolution 0.5 m) using 8‑neighbour moves.
    Only edges that pass `segment_free` with the same clearance are allowed.
    Returns a list of world (x, y) points (cell centres).  The base will add
    start/goal connectors if they are within 0.5 m, so we do not need to snap
    the exact start/goal positions.
    """
    # obtain a single grid for this clearance
    blocked, origin, res = occupancy_grid(clearance_m, 0.5)

    # helper to convert cell ↔ world centre
    def centre(cell):
        return xy_of(cell, origin, res)

    # map start / goal cells, abort if out of bounds or occupied
    try:
        start_cell = cell_of(start_xy, origin, res)
        goal_cell = cell_of(goal_xy, origin, res)
    except Exception:
        return None
    sx, sy = start_cell
    gx, gy = goal_cell
    if not (0 <= sx < blocked.shape[1] and 0 <= sy < blocked.shape[0]) \
       or not (0 <= gx < blocked.shape[1] and 0 <= gy < blocked.shape[0]):
        return None
    if blocked[sy, sx] or blocked[gy, gx]:
        return None

    # A* structures
    import heapq
    open_heap = []
    heapq.heappush(open_heap, (0.0, 0.0, start_cell, None))  # f, g, cell, parent
    came_from = {}
    g_score = {start_cell: 0.0}
    # cache segment_free results to avoid duplicate geometry checks
    seg_cache = {}

    # 8‑neighbour offsets
    neigh_offsets = [(dx, dy) for dx in (-1, 0, 1) for dy in (-1, 0, 1) if not (dx == dy == 0)]

    while open_heap:
        f, g, cur, parent = heapq.heappop(open_heap)
        if cur in came_from:
            continue
        came_from[cur] = parent
        if cur == goal_cell:
            break

        cx, cy = cur
        cur_pt = centre(cur)

        for dx, dy in neigh_offsets:
            nx, ny = cx + dx, cy + dy
            if not (0 <= nx < blocked.shape[1] and 0 <= ny < blocked.shape[0]):
                continue
            if blocked[ny, nx]:
                continue
            neighbor = (nx, ny)
            # edge feasibility (segment_free) – cache both directions
            key = (cur, neighbor) if cur <= neighbor else (neighbor, cur)
            if key in seg_cache:
                free = seg_cache[key]
            else:
                free = segment_free(cur_pt, centre(neighbor), clearance_m)
                seg_cache[key] = free
            if not free:
                continue

            # cost = Euclidean distance between cell centres
            n_pt = centre(neighbor)
            step_cost = math.hypot(n_pt[0] - cur_pt[0], n_pt[1] - cur_pt[1])
            tentative_g = g + step_cost
            if neighbor not in g_score or tentative_g < g_score[neighbor]:
                g_score[neighbor] = tentative_g
                # heuristic: straight‑line distance to goal centre
                goal_pt = centre(goal_cell)
                h = math.hypot(goal_pt[0] - n_pt[0], goal_pt[1] - n_pt[1])
                heapq.heappush(open_heap, (tentative_g + h, tentative_g, neighbor, cur))

    # reconstruct path if goal reached
    if goal_cell not in came_from:
        return None
    rev = []
    cur = goal_cell
    while cur is not None:
        rev.append(centre(cur))
        cur = came_from[cur]
    rev.reverse()
    return rev


def lookahead_target(path, pose):
    """
    Project the robot pose onto the given polyline and return a point that lies
    0.3 – 2.0 m ahead along the path (inclusive of the current segment).  If the
    remaining distance on the current segment is smaller than the minimum,
    the function may return a point on the next segment; if no such forward
    point exists, None is returned and the base will request a checked‑zero.
    """
    # reuse the base utilities that already implement the required logic
    proj = _base_loop_projection(path, pose[:2], _BASE_LOOP_ST.get("path_progress_s"))
    target = _base_loop_forward_target(path, pose, proj)
    return target


def follow_cmd(pose, target_xy):
    """
    Pure geometric follower.
    dist = Euclidean distance to target, e = bearing error (wrapped to [-π,π]).
    If |e| > 0.35 rad → v = 0, else v = min(0.3, 0.5*dist + 0.1).
    w = clamp(1.5*e, -0.4, 0.4).
    """
    x, y, yaw = pose
    tx, ty = target_xy

    # distance and bearing error
    dist = math.hypot(tx - x, ty - y)
    e = math.atan2(math.sin(math.atan2(ty - y, tx - x) - yaw),
                   math.cos(math.atan2(ty - y, tx - x) - yaw))

    if abs(e) > 0.35:
        v = 0.0
    else:
        v = min(0.3, 0.5 * dist + 0.1)

    w = max(-0.4, min(0.4, 1.5 * e))
    return v, w


def controller(t, pose, env): return _base_control_loop(t, pose, env)
# ========================= [END EDIT REGION] ===============================
```