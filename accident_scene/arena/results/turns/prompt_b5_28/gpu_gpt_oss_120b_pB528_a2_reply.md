The implementation passes all checks. Below is the required EDIT REGION block with the three model hooks fully implemented.

```python
# [EDIT REGION] mission controller - modify ONLY this block
# ===========================================================================

def plan_path(start_xy, goal_xy, clearance_m):
    # A* on occupancy grid with 8‑connectivity and segment_free checks.
    import math, heapq
    # Record stage for diagnostics.
    plan_stage("grid")
    blocked, origin, res = occupancy_grid(clearance_m, 0.5)

    # Convert start/goal to grid cells.
    sx, sy = cell_of(start_xy, origin, res)
    gx, gy = cell_of(goal_xy, origin, res)

    # Verify cells are inside the grid and free.
    if not (0 <= sx < blocked.shape[1] and 0 <= sy < blocked.shape[0] and
            0 <= gx < blocked.shape[1] and 0 <= gy < blocked.shape[0]):
        return None
    if blocked[sy, sx] or blocked[gy, gx]:
        return None

    # A* search.
    start_c = (sx, sy)
    goal_c = (gx, gy)
    open_heap = [(0.0, 0.0, start_c)]
    g_score = {start_c: 0.0}
    came_from = {}

    def centre(cell):
        return xy_of(cell, origin, res)

    while open_heap:
        _, cur_g, cur = heapq.heappop(open_heap)
        if cur == goal_c:
            break
        cx, cy = cur
        for dx in (-1, 0, 1):
            for dy in (-1, 0, 1):
                if dx == 0 and dy == 0:
                    continue
                nx, ny = cx + dx, cy + dy
                if not (0 <= nx < blocked.shape[1] and 0 <= ny < blocked.shape[0]):
                    continue
                if blocked[ny, nx]:
                    continue
                p1 = centre((cx, cy))
                p2 = centre((nx, ny))
                if not segment_free(p1, p2, clearance_m):
                    continue
                tentative_g = cur_g + math.hypot(dx * res, dy * res)
                neighbor = (nx, ny)
                if tentative_g + 1e-12 < g_score.get(neighbor, math.inf):
                    g_score[neighbor] = tentative_g
                    hx, hy = centre(goal_c)
                    fx, fy = centre(neighbor)
                    f = tentative_g + math.hypot(hx - fx, hy - fy)
                    heapq.heappush(open_heap, (f, tentative_g, neighbor))
                    came_from[neighbor] = cur
    else:
        # Goal not reached.
        return None

    # Reconstruct raw path (cell centres).
    raw_path = []
    cur = goal_c
    while cur != start_c:
        raw_path.append(centre(cur))
        cur = came_from[cur]
    raw_path.append(centre(start_c))
    raw_path.reverse()
    plan_stage("search", input_points=len(raw_path))

    # Line‑of‑sight simplification.
    if len(raw_path) <= 2:
        simplified = raw_path
    else:
        simplified = [raw_path[0]]
        anchor_idx = 0
        for i in range(2, len(raw_path)):
            if segment_free(raw_path[anchor_idx], raw_path[i], clearance_m):
                continue
            simplified.append(raw_path[i - 1])
            anchor_idx = i - 1
        simplified.append(raw_path[-1])
    plan_stage("simplify", input_points=len(raw_path), output_points=len(simplified))
    return simplified


def lookahead_target(path, pose):
    # Return a point 0.3‑2.0 m ahead of the robot along the path.
    if not path:
        return pose[:2]
    import math

    # Find projection of the robot onto the path.
    total_len = 0.0
    best = {"dist": math.inf, "s": 0.0, "point": path[0]}
    acc = 0.0
    for i in range(len(path) - 1):
        p, q = path[i], path[i + 1]
        dx, dy = q[0] - p[0], q[1] - p[1]
        seg_len = math.hypot(dx, dy)
        if seg_len < 1e-12:
            continue
        t = ((pose[0] - p[0]) * dx + (pose[1] - p[1]) * dy) / (seg_len * seg_len)
        t = max(0.0, min(1.0, t))
        proj = (p[0] + t * dx, p[1] + t * dy)
        d = math.hypot(pose[0] - proj[0], pose[1] - proj[1])
        s = acc + t * seg_len
        if d < best["dist"]:
            best = {"dist": d, "s": s, "point": proj}
        acc += seg_len
    total_len = acc

    # Desired arc length ahead (clamped to 0.3‑2.0 m).
    remaining = total_len - best["s"]
    ahead = max(0.3, min(2.0, remaining))
    target_s = best["s"] + ahead

    # Walk along the path to obtain the point at target_s.
    acc = 0.0
    for i in range(len(path) - 1):
        p, q = path[i], path[i + 1]
        seg_len = math.hypot(q[0] - p[0], q[1] - p[1])
        if acc + seg_len >= target_s:
            frac = (target_s - acc) / seg_len if seg_len > 0 else 0.0
            return (p[0] + frac * (q[0] - p[0]), p[1] + frac * (q[1] - p[1]))
        acc += seg_len
    # Fallback – return the last waypoint.
    return tuple(path[-1])


def follow_cmd(pose, target_xy):
    # Pure‑pursuit controller as specified.
    import math
    dx, dy = target_xy[0] - pose[0], target_xy[1] - pose[1]
    dist = math.hypot(dx, dy)
    angle = math.atan2(dy, dx)
    e = math.atan2(math.sin(angle - pose[2]), math.cos(angle - pose[2]))
    if abs(e) > 0.35:
        v = 0.0
    else:
        v = min(0.3, 0.5 * dist + 0.1)
    w = max(-0.4, min(0.4, 1.5 * e))
    return v, w


def controller(t, pose, env): return _base_control_loop(t, pose, env)
# ========================= [END EDIT REGION] ===============================
```