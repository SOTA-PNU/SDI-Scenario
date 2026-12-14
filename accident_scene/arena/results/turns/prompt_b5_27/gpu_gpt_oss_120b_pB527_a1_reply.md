# [EDIT REGION] mission controller - modify ONLY this block
# ===========================================================================
def plan_path(start_xy, goal_xy, clearance_m):
    # A* on occupancy grid with 0.5 m resolution, 8‑connected moves,
    # using segment_free to validate edges. Returns list of (x, y) world points
    # or None if no feasible path.
    blocked, origin, res = occupancy_grid(clearance_m, 0.5)

    # Convert start / goal to cell indices.
    sx, sy = cell_of(start_xy, origin, res)
    gx, gy = cell_of(goal_xy, origin, res)

    # Bounds and occupancy checks.
    if not (0 <= sx < blocked.shape[1] and 0 <= sy < blocked.shape[0]) or blocked[sy, sx]:
        return None
    if not (0 <= gx < blocked.shape[1] and 0 <= gy < blocked.shape[0]) or blocked[gy, gx]:
        return None

    # Deterministic 8‑neighbour order.
    neighbours = [(-1, -1), (-1, 0), (-1, 1),
                  (0, -1),  (0, 1),
                  (1, -1),  (1, 0), (1, 1)]

    open_heap = []
    heapq.heappush(open_heap, (0.0, (sx, sy)))
    came_from = {}
    g_score = {(sx, sy): 0.0}

    while open_heap:
        _, current = heapq.heappop(open_heap)
        if current == (gx, gy):
            # Reconstruct world‑point path.
            cells = []
            cur = current
            while cur != (sx, sy):
                cells.append(cur)
                cur = came_from[cur]
            cells.append((sx, sy))
            cells.reverse()
            return [xy_of(c, origin, res) for c in cells]

        cx, cy = current
        for dx, dy in neighbours:
            nx, ny = cx + dx, cy + dy
            if not (0 <= nx < blocked.shape[1] and 0 <= ny < blocked.shape[0]):
                continue
            if blocked[ny, nx]:
                continue
            # Verify geometric feasibility of the edge.
            p = xy_of((cx, cy), origin, res)
            q = xy_of((nx, ny), origin, res)
            if not segment_free(p, q, clearance_m):
                continue
            tentative_g = g_score[current] + math.hypot(dx * res, dy * res)
            neighbor = (nx, ny)
            if tentative_g < g_score.get(neighbor, math.inf):
                came_from[neighbor] = current
                g_score[neighbor] = tentative_g
                h = math.hypot((gx - nx) * res, (gy - ny) * res)
                heapq.heappush(open_heap, (tentative_g + h, neighbor))
    return None


def lookahead_target(path, pose):
    # Return a point 0.3‑2.0 m ahead of the robot projection on the path,
    # using the same rules as the base forward‑target logic.
    cfg = _BASE_LOOP_CFG
    proj = _base_loop_projection(path, pose[:2])
    same_seg = (1.0 - proj["fraction"]) * proj["length"]
    if same_seg < cfg["target_min_ahead_m"] - 1e-12:
        # No forward range – fall back to the last path point; guard will handle it.
        return path[-1]
    ahead = max(cfg["target_min_ahead_m"],
                min(cfg["target_max_ahead_m"], same_seg))
    return _base_loop_point_at_s(path, min(proj["total"], proj["s"] + ahead))


def follow_cmd(pose, target_xy):
    # Pure geometric controller – no object handling.
    tx, ty = target_xy
    x, y, yaw = pose
    dist = math.hypot(tx - x, ty - y)
    e = math.atan2(ty - y, tx - x) - yaw
    e = math.atan2(math.sin(e), math.cos(e))  # wrap to [-π, π]
    if abs(e) > 0.35:
        v = 0.0
    else:
        v = min(0.3, 0.5 * dist + 0.1)
    w = max(-0.4, min(0.4, 1.5 * e))
    return v, w


def controller(t, pose, env): return _base_control_loop(t, pose, env)
# ========================= [END EDIT REGION] ===============================