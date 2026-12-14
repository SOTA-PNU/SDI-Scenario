```python
# [EDIT REGION] mission controller - modify ONLY this block
# ===========================================================================

def plan_path(start_xy, goal_xy, clearance_m):
    """
    Simple A* planner on the occupancy grid.
    Returns a list of world (x, y) points including the exact start and goal.
    """
    import math, heapq

    # ---- grid generation -------------------------------------------------
    plan_stage("grid")
    blocked, origin, res = occupancy_grid(clearance_m, 0.5)

    # ---- convert start / goal to cells -----------------------------------
    sx, sy = cell_of(start_xy, origin, res)
    gx, gy = cell_of(goal_xy, origin, res)

    # ---- A* search -------------------------------------------------------
    plan_stage("search")
    start = (sx, sy)
    goal = (gx, gy)

    def cell_center(cell):
        return xy_of(cell, origin, res)

    def neighbors(cell):
        ix, iy = cell
        for dx in (-1, 0, 1):
            for dy in (-1, 0, 1):
                if dx == 0 and dy == 0:
                    continue
                nx, ny = ix + dx, iy + dy
                if not (0 <= nx < blocked.shape[1] and 0 <= ny < blocked.shape[0]):
                    continue
                if blocked[ny, nx]:
                    continue
                p = cell_center(cell)
                q = cell_center((nx, ny))
                if not segment_free(p, q, clearance_m):
                    continue
                yield (nx, ny)

    # heuristic: Euclidean distance (in world meters)
    goal_world = goal_xy
    def heuristic(cell):
        cx, cy = cell_center(cell)
        return math.hypot(cx - goal_world[0], cy - goal_world[1])

    open_heap = []
    heapq.heappush(open_heap, (heuristic(start), 0.0, start))
    came_from = {}
    g_score = {start: 0.0}
    found = False

    while open_heap:
        _, cur_g, current = heapq.heappop(open_heap)
        if current == goal:
            found = True
            break
        # skip stale entries
        if cur_g > g_score.get(current, math.inf):
            continue
        for nb in neighbors(current):
            tentative_g = cur_g + math.hypot(nb[0] - current[0], nb[1] - current[1]) * res
            if tentative_g + 1e-12 < g_score.get(nb, math.inf):
                came_from[nb] = current
                g_score[nb] = tentative_g
                f = tentative_g + heuristic(nb)
                heapq.heappush(open_heap, (f, tentative_g, nb))

    # ---- reconstruct path ------------------------------------------------
    raw_path = []
    if found:
        rev = [goal]
        while rev[-1] != start:
            rev.append(came_from[rev[-1]])
        rev.reverse()
        # convert cells to world points (centres)
        raw_path = [cell_center(c) for c in rev]

    # ---- build final point list (keep exact start/goal) ------------------
    # raw_path already contains start and goal cell centres; we replace them
    # with the exact start/goal positions to satisfy the endpoint‑gap rule.
    if raw_path:
        raw_path[0] = tuple(start_xy)
        raw_path[-1] = tuple(goal_xy)

    plan_stage("simplify", input_points=len(raw_path), output_points=len(raw_path))

    # ---- validation -------------------------------------------------------
    plan_stage("validate")
    result = validate_plan(raw_path)
    if result["accepted"]:
        # base expects a plain list/tuple of (x, y) points.
        return result["path"]
    # on failure return None – base will treat it as “no path”.
    return None


def lookahead_target(path, pose):
    """
    Return a point on *path* that lies 0.3–2.0 m ahead of the robot’s
    projection onto the path.  If the remaining path is shorter than the
    minimum forward distance, None is returned (base will handle the fallback).
    """
    import math

    # find the closest point on the polyline and the arc length to it
    best_dist = math.inf
    best_s = 0.0          # arc length from path start to projection
    best_idx = 0
    best_frac = 0.0
    total_len = 0.0

    px, py = pose[0], pose[1]

    for i in range(len(path) - 1):
        ax, ay = path[i]
        bx, by = path[i + 1]
        dx, dy = bx - ax, by - ay
        seg_len = math.hypot(dx, dy)
        if seg_len < 1e-12:
            continue
        t = ((px - ax) * dx + (py - ay) * dy) / (seg_len * seg_len)
        t = max(0.0, min(1.0, t))
        proj_x = ax + t * dx
        proj_y = ay + t * dy
        d = math.hypot(px - proj_x, py - proj_y)
        s = total_len + t * seg_len
        if d < best_dist:
            best_dist = d
            best_s = s
            best_idx = i
            best_frac = t
        total_len += seg_len

    # no valid segment (should not happen)
    if total_len == 0.0:
        return None

    # distance remaining on the current segment after the projection
    cur_seg_len = math.hypot(path[best_idx + 1][0] - path[best_idx][0],
                             path[best_idx + 1][1] - path[best_idx][1])
    remaining_on_seg = (1.0 - best_frac) * cur_seg_len

    # desired forward distance (clamped to allowed range)
    ahead = max(0.3, min(2.0, remaining_on_seg))

    target_s = best_s + ahead
    target_s = min(target_s, total_len)  # do not go past the end

    # walk the path again to locate the point at target_s
    acc = 0.0
    for i in range(len(path) - 1):
        ax, ay = path[i]
        bx, by = path[i + 1]
        seg_len = math.hypot(bx - ax, by - ay)
        if acc + seg_len >= target_s - 1e-12:
            remain = target_s - acc
            if seg_len < 1e-12:
                return (bx, by)
            f = remain / seg_len
            return (ax + f * (bx - ax), ay + f * (by - ay))
        acc += seg_len

    # fallback – should only happen when target_s is exactly at the end
    return tuple(path[-1])


def follow_cmd(pose, target_xy):
    """
    Pure geometric follower: speed limited to v∈[0,0.3] m/s,
    angular speed limited to w∈[-0.4,0.4] rad/s.
    """
    import math

    dx = target_xy[0] - pose[0]
    dy = target_xy[1] - pose[1]
    dist = math.hypot(dx, dy)
    angle_to_target = math.atan2(dy, dx)
    e = angle_to_target - pose[2]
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