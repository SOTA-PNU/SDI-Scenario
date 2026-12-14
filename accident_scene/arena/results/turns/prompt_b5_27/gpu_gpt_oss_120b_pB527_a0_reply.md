```python
# [EDIT REGION] mission controller - modify ONLY this block
# ===========================================================================

def plan_path(start_xy, goal_xy, clearance_m):
    """
    A* on the occupancy grid (resolution 0.5 m) with 8‑direction moves.
    Cells are connected only if their centres are free according to
    ``segment_free`` for the given clearance.  The returned path consists of
    world points (x, y) at cell centres and is simplified by removing
    intermediate points that can be skipped while keeping the segment free.
    If start or goal is blocked or no path is found, ``None`` is returned.
    """
    # obtain a copy of the occupancy grid for this clearance
    blocked, origin, res = occupancy_grid(clearance_m, 0.5)

    # map start/goal to cell indices
    sx, sy = cell_of(start_xy, origin, res)
    gx, gy = cell_of(goal_xy, origin, res)

    max_ix = blocked.shape[1] - 1
    max_iy = blocked.shape[0] - 1

    # sanity checks – start/goal must lie inside the grid and be free
    if not (0 <= sx <= max_ix and 0 <= sy <= max_iy) or blocked[sy, sx]:
        return None
    if not (0 <= gx <= max_ix and 0 <= gy <= max_iy) or blocked[gy, gx]:
        return None

    # A* --------------------------------------------------------------------
    open_set = []
    heapq.heappush(open_set, (0.0, (sx, sy)))
    came_from = {}
    g_score = {(sx, sy): 0.0}

    def heuristic(cell):
        cx, cy = xy_of(cell, origin, res)
        return math.hypot(cx - goal_xy[0], cy - goal_xy[1])

    while open_set:
        _, current = heapq.heappop(open_set)
        if current == (gx, gy):
            # reconstruct cell path
            rev = []
            while current in came_from:
                rev.append(current)
                current = came_from[current]
            rev.append((sx, sy))
            rev.reverse()
            # world points
            path = [xy_of(c, origin, res) for c in rev]

            # --------------------------------------------------------------
            # simple shortcut simplification: keep a point only if the next
            # point cannot be reached directly from the last kept point.
            simplified = [path[0]]
            anchor = path[0]
            i = 1
            while i < len(path) - 1:
                # try to skip the current point
                if segment_free(anchor, path[i + 1], clearance_m):
                    i += 1
                    continue
                # cannot skip – keep it
                anchor = path[i]
                simplified.append(anchor)
                i += 1
            if simplified[-1] != path[-1]:
                simplified.append(path[-1])
            return simplified

        cx, cy = current
        for dx in (-1, 0, 1):
            for dy in (-1, 0, 1):
                if dx == 0 and dy == 0:
                    continue
                nx, ny = cx + dx, cy + dy
                if not (0 <= nx <= max_ix and 0 <= ny <= max_iy):
                    continue
                if blocked[ny, nx]:
                    continue
                p = xy_of((cx, cy), origin, res)
                q = xy_of((nx, ny), origin, res)
                if not segment_free(p, q, clearance_m):
                    continue
                tentative_g = g_score[current] + math.hypot(dx, dy) * res
                neighbor = (nx, ny)
                if tentative_g < g_score.get(neighbor, float('inf')):
                    came_from[neighbor] = current
                    g_score[neighbor] = tentative_g
                    f = tentative_g + heuristic(neighbor)
                    heapq.heappush(open_set, (f, neighbor))

    # no path found
    return None


def lookahead_target(path, pose):
    """
    Return a point on *path* that lies 0.3 – 2.0 m ahead of the robot
    projection on the path.  The point is chosen by moving forward from the
    projection as far as possible within the allowed window, respecting the
    end of the path.
    """
    # projection of the robot on the path (uses the same code as the base)
    proj = _base_loop_projection(path, pose[:2], _BASE_LOOP_ST.get("path_progress_s"))
    # distance that can be taken on the current segment
    seg_remain = proj["length"] * (1.0 - proj["fraction"])
    # desired advance – at least min_ahead, at most max_ahead,
    # but not exceeding what the current segment offers.
    desired = max(_BASE_LOOP_CFG["target_min_ahead_m"],
                  min(_BASE_LOOP_CFG["target_max_ahead_m"], seg_remain))
    # target arc‑length along the whole path
    target_s = proj["s"] + desired
    # clamp to the total length of the path
    target_s = min(target_s, proj["total"])
    # retrieve the world point at that arc‑length
    return _base_loop_point_at_s(path, target_s)


def follow_cmd(pose, target_xy):
    """
    Pure pursuit controller.
    ``v`` is limited to [0, 0.3] m/s, ``w`` to [‑0.4, 0.4] rad/s.
    """
    dx = target_xy[0] - pose[0]
    dy = target_xy[1] - pose[1]
    dist = math.hypot(dx, dy)
    # angle error wrapped to [‑π, π]
    e = math.atan2(dy, dx) - pose[2]
    e = math.atan2(math.sin(e), math.cos(e))

    if abs(e) > 0.35:
        v = 0.0
    else:
        v = min(0.3, 0.5 * dist + 0.1)

    w = max(-0.4, min(0.4, 1.5 * e))
    return v, w


def controller(t, pose, env): return _base_control_loop(t, pose, env)
# ========================= [END EDIT REGION] ===============================
```