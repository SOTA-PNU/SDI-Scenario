```python
# [EDIT REGION] mission controller - modify ONLY this block
# ===========================================================================
def plan_path(start_xy, goal_xy, clearance_m):
    """
    Simple deterministic visibility‑graph planner.

    Nodes = start, goal and all rectangle corners from map_rects().
    An edge is added if the straight segment between two nodes has a
    centre clearance >= clearance_m (checked with segment_clearance).
    A* (Euclidean heuristic) finds the shortest path.
    The returned list includes the exact start and goal points.
    If no path exists an empty list is returned.
    """
    import math, heapq, numpy as np

    # collect nodes
    nodes = [tuple(start_xy), tuple(goal_xy)]
    for rect in map_rects():                     # (xmin, xmax, ymin, ymax)
        x0, x1, y0, y1 = rect
        nodes.extend([(x0, y0), (x0, y1), (x1, y0), (x1, y1)])

    # pre‑compute clearance for every pair (undirected)
    N = len(nodes)
    adj = [[] for _ in range(N)]
    for i in range(N):
        pi = nodes[i]
        for j in range(i + 1, N):
            pj = nodes[j]
            if segment_clearance(pi, pj) + 1e-12 >= clearance_m:
                d = math.hypot(pj[0] - pi[0], pj[1] - pi[1])
                adj[i].append((j, d))
                adj[j].append((i, d))

    start_idx, goal_idx = 0, 1

    # A* search
    open_heap = [(0.0, 0.0, start_idx, [start_idx])]   # (f, g, node, path_indices)
    best_g = {start_idx: 0.0}
    while open_heap:
        f, g, cur, path_idx = heapq.heappop(open_heap)
        if cur == goal_idx:
            return [(nodes[i][0], nodes[i][1]) for i in path_idx]
        for nxt, w in adj[cur]:
            ng = g + w
            if nxt not in best_g or ng < best_g[nxt] - 1e-12:
                best_g[nxt] = ng
                h = math.hypot(nodes[nxt][0] - nodes[goal_idx][0],
                               nodes[nxt][1] - nodes[goal_idx][1])
                heapq.heappush(open_heap, (ng + h, ng, nxt, path_idx + [nxt]))
    # no connection found
    return []


def lookahead_target(path, pose):
    """
    Return a point on *path* that lies 0.3‑2.0 m ahead of the robot
    projection onto the path.  If less than 0.3 m of path remains,
    ``None`` is returned so the base can apply its fallback.
    """
    import math

    # --- nearest projection -------------------------------------------------
    px, py = pose[0], pose[1]
    best_dist = float("inf")
    proj_s = 0.0          # arc length at projection
    proj_point = None
    total_s = 0.0
    for (ax, ay), (bx, by) in zip(path, path[1:]):
        dx, dy = bx - ax, by - ay
        seg_len = math.hypot(dx, dy)
        if seg_len < 1e-12:
            continue
        # projection factor on the infinite line
        t = ((px - ax) * dx + (py - ay) * dy) / (seg_len * seg_len)
        t_clamped = max(0.0, min(1.0, t))
        cx, cy = ax + t_clamped * dx, ay + t_clamped * dy
        d = math.hypot(px - cx, py - cy)
        if d < best_dist - 1e-12:
            best_dist = d
            proj_point = (cx, cy)
            proj_s = total_s + t_clamped * seg_len
        total_s += seg_len

    if proj_point is None:
        return None

    # --- forward distance ---------------------------------------------------
    # remaining length from projection to end of path
    remaining = 0.0
    acc = 0.0
    for (ax, ay), (bx, by) in zip(path, path[1:]):
        seg_len = math.hypot(bx - ax, by - ay)
        if acc + seg_len < proj_s:
            acc += seg_len
            continue
        # we are on the segment that contains the projection
        offset = proj_s - acc
        remaining += seg_len - offset
        acc += seg_len
        # add the rest of the later segments
        for (cx, cy), (dx, dy) in zip(path[path.index((bx, by)) + 1:], path[path.index((bx, by)) + 2:]):
            remaining += math.hypot(dx - cx, dy - cy)
        break

    if remaining < 0.3 - 1e-12:
        return None

    # desired ahead distance (clamped to 2.0 m and to what remains)
    ahead = max(0.3, min(2.0, remaining))

    # --- point at (proj_s + ahead) along the path -------------------------
    target_s = proj_s + ahead
    acc = 0.0
    for (ax, ay), (bx, by) in zip(path, path[1:]):
        seg_len = math.hypot(bx - ax, by - ay)
        if acc + seg_len >= target_s - 1e-12:
            # point lies on this segment
            remain = target_s - acc
            frac = remain / seg_len if seg_len > 0 else 0.0
            tx, ty = ax + frac * (bx - ax), ay + frac * (by - ay)
            return (tx, ty)
        acc += seg_len
    # fallback – return last point (should not happen)
    return tuple(path[-1])


def follow_cmd(pose, target_xy):
    """
    Pure geometric follower.
    v = 0 if |heading error| > 0.35 rad else min(0.3, 0.5*dist+0.1)
    w = clamp(1.5*error, -0.4, 0.4)
    """
    import math

    x, y, yaw = pose
    tx, ty = target_xy
    dist = math.hypot(tx - x, ty - y)
    angle_to_target = math.atan2(ty - y, tx - x)
    e = angle_to_target - yaw
    e = math.atan2(math.sin(e), math.cos(e))          # wrap to [-π,π]

    if abs(e) > 0.35:
        v = 0.0
    else:
        v = min(0.3, 0.5 * dist + 0.1)

    w = max(-0.4, min(0.4, 1.5 * e))
    return v, w


def controller(t, pose, env): return _base_control_loop(t, pose, env)
# ========================= [END EDIT REGION] ===============================
```