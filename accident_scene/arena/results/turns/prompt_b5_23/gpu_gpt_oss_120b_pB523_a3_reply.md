```python
# [EDIT REGION] mission controller - modify ONLY this block
# ===========================================================================
def plan_path(start_xy, goal_xy, clearance_m):
    """Return a collision‑free polyline from *start_xy* to *goal_xy* respecting
    *clearance_m* (centre to map distance).  A deterministic 4‑connected grid A*
    search is used.  Grid resolution is 0.2 m.  Cells whose centre clearance is
    less than *clearance_m* are blocked.  The start and goal points are kept
    exactly (the base validates the first and last points).
    """
    import math, heapq
    res = 0.2
    wx0, wx1, wy0, wy1 = WALLS
    min_x, max_x = wx0, wx1
    min_y, max_y = wy0, wy1
    nx = int(math.ceil((max_x - min_x) / res)) + 1
    ny = int(math.ceil((max_y - min_y) / res)) + 1
    # Slight safety margin to avoid tight corridors.
    safety_margin = 0.05
    free = [[False] * ny for _ in range(nx)]
    for i in range(nx):
        cx = min_x + i * res
        for j in range(ny):
            cy = min_y + j * res
            if map_clearance(cx, cy) >= clearance_m + safety_margin:
                free[i][j] = True

    def cell_center(i, j):
        return (min_x + i * res, min_y + j * res)

    # 4‑connected neighbours – deterministic order.
    neigh_offsets = [(1, 0), (0, 1), (-1, 0), (0, -1)]

    start_id = ('s',)
    goal_id = ('g',)

    def heuristic(pt):
        return math.hypot(pt[0] - goal_xy[0], pt[1] - goal_xy[1])

    def edge_ok(p, q):
        return segment_clearance(p, q) >= clearance_m

    open_heap = []
    heapq.heappush(open_heap, (heuristic(start_xy), 0.0, start_id, start_xy))
    g_score = {start_id: 0.0}
    came_from = {}
    visited = set()

    while open_heap:
        f, g, node, pt = heapq.heappop(open_heap)
        if node in visited:
            continue
        visited.add(node)

        if node == goal_id:
            # reconstruct path
            rev = []
            cur = node
            while cur != start_id:
                prev, cur_pt = came_from[cur]
                rev.append(cur_pt)
                cur = prev
            rev.append(start_xy)
            rev.reverse()
            if rev[-1] != goal_xy:
                rev.append(goal_xy)
            return rev

        if node == start_id:
            # connect start to free neighbours
            for i in range(nx):
                for j in range(ny):
                    if not free[i][j]:
                        continue
                    cell_pt = cell_center(i, j)
                    if not edge_ok(start_xy, cell_pt):
                        continue
                    nid = (i, j)
                    tentative_g = g + math.hypot(cell_pt[0] - pt[0], cell_pt[1] - pt[1])
                    if nid in g_score and tentative_g >= g_score[nid]:
                        continue
                    g_score[nid] = tentative_g
                    heapq.heappush(open_heap,
                                   (tentative_g + heuristic(cell_pt), tentative_g, nid, cell_pt))
                    came_from[nid] = (node, cell_pt)
            # direct connection to goal if possible
            if edge_ok(start_xy, goal_xy):
                nid = goal_id
                tentative_g = g + math.hypot(goal_xy[0] - pt[0], goal_xy[1] - pt[1])
                if nid not in g_score or tentative_g < g_score[nid]:
                    g_score[nid] = tentative_g
                    heapq.heappush(open_heap, (tentative_g, tentative_g, nid, goal_xy))
                    came_from[nid] = (node, goal_xy)
            continue

        # node is a grid cell
        i, j = node
        cur_pt = pt
        for di, dj in neigh_offsets:
            ni, nj = i + di, j + dj
            if 0 <= ni < nx and 0 <= nj < ny and free[ni][nj]:
                npt = cell_center(ni, nj)
                if not edge_ok(cur_pt, npt):
                    continue
                nid = (ni, nj)
                tentative_g = g + math.hypot(npt[0] - cur_pt[0], npt[1] - cur_pt[1])
                if nid in g_score and tentative_g >= g_score[nid]:
                    continue
                g_score[nid] = tentative_g
                heapq.heappush(open_heap,
                               (tentative_g + heuristic(npt), tentative_g, nid, npt))
                came_from[nid] = (node, npt)
        # try direct connection to goal
        if edge_ok(cur_pt, goal_xy):
            nid = goal_id
            tentative_g = g + math.hypot(goal_xy[0] - cur_pt[0], goal_xy[1] - cur_pt[1])
            if nid not in g_score or tentative_g < g_score[nid]:
                g_score[nid] = tentative_g
                heapq.heappush(open_heap, (tentative_g, tentative_g, nid, goal_xy))
                came_from[nid] = (node, goal_xy)

    return None


def lookahead_target(path, pose):
    """Return a point on *path* that lies 0.3–2.0 m ahead of the robot's projection
    onto the path.  If the remaining path after the projection is shorter than
    0.3 m the last point of the path is returned.
    """
    import math

    def project(pt, pts):
        best = {'dist': float('inf'), 's': 0.0, 'point': pts[0],
                'index': 0, 'fraction': 0.0, 'length': 0.0}
        total = 0.0
        for idx in range(len(pts) - 1):
            a, b = pts[idx], pts[idx + 1]
            dx, dy = b[0] - a[0], b[1] - a[1]
            seg_len = math.hypot(dx, dy)
            if seg_len < 1e-12:
                continue
            t = ((pt[0] - a[0]) * dx + (pt[1] - a[1]) * dy) / (seg_len * seg_len)
            t = max(0.0, min(1.0, t))
            proj = (a[0] + t * dx, a[1] + t * dy)
            d = math.hypot(proj[0] - pt[0], proj[1] - pt[1])
            if d < best['dist'] - 1e-12:
                best.update({'dist': d, 's': total + t * seg_len, 'point': proj,
                             'index': idx, 'fraction': t, 'length': seg_len})
            total += seg_len
        best['total'] = total
        return best

    robot_xy = pose[:2]
    proj = project(robot_xy, path)
    s = proj['s']
    total_len = proj['total']
    remaining = total_len - s
    if remaining < 0.3:
        return path[-1]

    look_ahead = max(0.3, min(1.0, 2.0, remaining))
    target_s = s + look_ahead

    acc = 0.0
    for a, b in zip(path, path[1:]):
        seg_len = math.hypot(b[0] - a[0], b[1] - a[1])
        if acc + seg_len >= target_s:
            remain = target_s - acc
            if seg_len < 1e-12:
                return a
            frac = remain / seg_len
            return (a[0] + frac * (b[0] - a[0]), a[1] + frac * (b[1] - a[1]))
        acc += seg_len
    return path[-1]


def follow_cmd(pose, target_xy):
    """Pure‑pursuit controller returning (v, w) bounded as required."""
    import math
    x, y, yaw = pose
    tx, ty = target_xy
    dx, dy = tx - x, ty - y
    dist = math.hypot(dx, dy)
    e = math.atan2(dy, dx) - yaw
    e = math.atan2(math.sin(e), math.cos(e))
    if abs(e) > 0.35:
        v = 0.0
    else:
        v = min(0.3, 0.5 * dist + 0.1)
    w = max(-0.4, min(0.4, 1.5 * e))
    return v, w


def controller(t, pose, env):
    return _base_control_loop(t, pose, env)
# ========================= [END EDIT REGION] ===============================
```