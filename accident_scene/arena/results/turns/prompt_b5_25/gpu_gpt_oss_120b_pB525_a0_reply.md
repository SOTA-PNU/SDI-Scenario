```python
# [EDIT REGION] mission controller - modify ONLY this block
# ===========================================================================
def plan_path(start_xy, goal_xy, clearance_m):
    """
    Simple deterministic grid A* planner.

    * Grid resolution 0.2 m (covers the whole arena).
    * 8‑connectivity, each edge is accepted only if
      ``segment_clearance`` between the two cell centres ≥ ``clearance_m``.
    * Cell centres are kept only if their own ``map_clearance`` ≥ ``clearance_m``.
    * The returned polyline must start / end ≤0.5 m from the real start / goal
      (otherwise ``validate_plan`` will reject it).  If no free cell satisfies
      that requirement the function returns ``None`` so the base will retry with
      a smaller clearance.
    """
    import math
    import heapq

    # ------------------------------------------------------------------
    # grid definition
    # ------------------------------------------------------------------
    res = 0.2  # metres – a compromise between resolution and speed
    wx0, wx1, wy0, wy1 = WALLS

    # number of cells in each direction
    nx = int(math.ceil((wx1 - wx0) / res))
    ny = int(math.ceil((wy1 - wy0) / res))

    # helper: world coordinate of a cell centre
    def cell_center(ix, iy):
        return (wx0 + (ix + 0.5) * res, wy0 + (iy + 0.5) * res)

    # ------------------------------------------------------------------
    # build set of traversable cells (centre clearance ≥ clearance_m)
    # ------------------------------------------------------------------
    free = set()
    for ix in range(nx):
        cx = wx0 + (ix + 0.5) * res
        for iy in range(ny):
            cy = wy0 + (iy + 0.5) * res
            if map_clearance(cx, cy) >= clearance_m:
                free.add((ix, iy))

    # ------------------------------------------------------------------
    # locate start / goal cells (must be ≤0.5 m from the true points)
    # ------------------------------------------------------------------
    def nearest_free(point):
        px, py = point
        best = None
        best_dist = 1e9
        # examine cells whose centre lies inside a 0.5 m disc around the point
        ix0 = int(math.floor((px - 0.5 - wx0) / res))
        ix1 = int(math.ceil((px + 0.5 - wx0) / res))
        iy0 = int(math.floor((py - 0.5 - wy0) / res))
        iy1 = int(math.ceil((py + 0.5 - wy0) / res))
        for ix in range(ix0, ix1 + 1):
            for iy in range(iy0, iy1 + 1):
                if (ix, iy) not in free:
                    continue
                cx, cy = cell_center(ix, iy)
                d = math.hypot(cx - px, cy - py)
                if d < best_dist:
                    best_dist = d
                    best = (ix, iy)
        return best, best_dist

    start_cell, start_dist = nearest_free(start_xy)
    goal_cell, goal_dist = nearest_free(goal_xy)

    # if we cannot find a free cell within the allowed 0.5 m, give up
    if start_cell is None or goal_cell is None:
        return None

    # ------------------------------------------------------------------
    # A* search
    # ------------------------------------------------------------------
    neighbor_offsets = [(-1, 0), (1, 0), (0, -1), (0, 1),
                        (-1, -1), (1, -1), (-1, 1), (1, 1)]

    def heuristic(ix, iy):
        cx, cy = cell_center(ix, iy)
        gx, gy = cell_center(*goal_cell)
        return math.hypot(cx - gx, cy - gy)

    open_set = []
    heapq.heappush(open_set, (heuristic(*start_cell), 0.0, start_cell))
    came_from = {}
    g_score = {start_cell: 0.0}
    found = False

    while open_set:
        _, cur_g, current = heapq.heappop(open_set)
        if current == goal_cell:
            found = True
            break

        cx, cy = cell_center(*current)

        for dx, dy in neighbor_offsets:
            nxt = (current[0] + dx, current[1] + dy)
            if nxt not in free:
                continue

            # edge clearance test
            nx, ny = cell_center(*nxt)
            if segment_clearance((cx, cy), (nx, ny)) < clearance_m:
                continue

            # cost = Euclidean distance of the edge
            edge_len = math.hypot(nx - cx, ny - cy)
            tentative_g = cur_g + edge_len

            if nxt not in g_score or tentative_g < g_score[nxt] - 1e-12:
                g_score[nxt] = tentative_g
                f_score = tentative_g + heuristic(*nxt)
                heapq.heappush(open_set, (f_score, tentative_g, nxt))
                came_from[nxt] = current

    if not found:
        return None

    # ------------------------------------------------------------------
    # reconstruct path (list of world (x,y) points)
    # ------------------------------------------------------------------
    path_cells = []
    cur = goal_cell
    while cur != start_cell:
        path_cells.append(cur)
        cur = came_from[cur]
    path_cells.append(start_cell)
    path_cells.reverse()

    path = [cell_center(ix, iy) for ix, iy in path_cells]

    # ``validate_plan`` will add the exact start / goal connectors if they are
    # slightly off, so we simply return the cell‑centre polyline.
    return path


def lookahead_target(path, pose):
    """
    Return a point on *path* that lies 0.3 – 2.0 m ahead of the robot’s
    projection onto the path.  If the remaining forward distance is less than
    the minimum required, ``None`` is returned so the base will request a
    checked‑zero.
    """
    import math

    # ------------------------------------------------------------------
    # find the nearest projection of the robot onto the polyline
    # ------------------------------------------------------------------
    robot_x, robot_y = pose[0], pose[1]
    best = None
    best_dist = 1e9
    total_s = 0.0
    best_record = None

    for i, (p, q) in enumerate(zip(path, path[1:])):
        px, py = p
        qx, qy = q
        dx, dy = qx - px, qy - py
        seg_len = math.hypot(dx, dy)
        if seg_len < 1e-12:
            continue
        # projection fraction on the segment
        t = ((robot_x - px) * dx + (robot_y - py) * dy) / (seg_len * seg_len)
        t = max(0.0, min(1.0, t))
        proj_x = px + t * dx
        proj_y = py + t * dy
        dist = math.hypot(robot_x - proj_x, robot_y - proj_y)
        if dist < best_dist - 1e-12 or (abs(dist - best_dist) < 1e-12 and total_s + t * seg_len < best_record["s"]):
            best_dist = dist
            best_record = {
                "point": (proj_x, proj_y),
                "s": total_s + t * seg_len,
                "segment_len": seg_len,
                "fraction": t,
                "index": i,
                "total": total_s + seg_len,
            }
        total_s += seg_len

    if best_record is None:
        return None

    cfg_min = _BASE_LOOP_CFG["target_min_ahead_m"]
    cfg_max = _BASE_LOOP_CFG["target_max_ahead_m"]

    # remaining distance on the current segment after the projection
    remaining_on_seg = (1.0 - best_record["fraction"]) * best_record["segment_len"]

    # Desired forward distance respecting the limits
    if remaining_on_seg >= cfg_min:
        ahead = min(cfg_max, remaining_on_seg)
    else:
        # need to look into following segments
        needed = cfg_min - remaining_on_seg
        forward = remaining_on_seg
        # walk forward through subsequent segments until we have at least cfg_min
        idx = best_record["index"] + 1
        while needed > 0.0 and idx < len(path) - 1:
            seg_len = math.hypot(path[idx + 1][0] - path[idx][0],
                                 path[idx + 1][1] - path[idx][1])
            take = min(seg_len, needed)
            forward += take
            needed -= take
            idx += 1
        if forward < cfg_min - 1e-12:
            return None
        ahead = min(cfg_max, forward)

    target_s = best_record["s"] + ahead
    # Use the helper that converts an arc‑length to a point on the path
    target_pt = _base_loop_point_at_s(path, target_s)
    return target_pt


def follow_cmd(pose, target_xy):
    """
    Pure pursuit style controller without any object handling.
    Returns (v, w) before clipping – the base will clip to the allowed limits.
    """
    import math

    x, y, yaw = pose
    tx, ty = target_xy

    # distance and bearing error
    dx, dy = tx - x, ty - y
    dist = math.hypot(dx, dy)
    bearing = math.atan2(dy, dx)
    e = bearing - yaw
    # wrap to [-π, π]
    e = math.atan2(math.sin(e), math.cos(e))

    # speed command
    if abs(e) > 0.35:
        v = 0.0
    else:
        v = min(0.3, 0.5 * dist + 0.1)

    # angular command (clamped later by the base)
    w = max(-0.4, min(0.4, 1.5 * e))

    return v, w


def controller(t, pose, env): return _base_control_loop(t, pose, env)
# ========================= [END EDIT REGION] ===============================
```