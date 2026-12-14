```python
# [EDIT REGION] mission controller - modify ONLY this block
# ===========================================================================
def plan_path(start_xy, goal_xy, clearance_m):
    """
    Grid‑based A* planner.
    - 8‑connected grid with cell size 0.2 m (deterministic order).
    - A cell is free if its centre clearance ≥ clearance_m.
    - Edge between two cells (or start/goal) is allowed only if the
      straight segment clearance ≥ clearance_m (checked via segment_clearance).
    - After a path is found it is simplified by repeatedly skipping intermediate
      vertices while the direct segment stays clearance‑valid.
    Returns a list of (x, y) points (including the exact start and goal positions
    if they are within clearance).  If no path is found, returns None.
    """
    import math
    import heapq
    import numpy as np

    # grid resolution – small enough for the warehouse but deterministic
    step = 0.2
    wx0, wx1, wy0, wy1 = WALLS

    # generate free cells
    xs = np.arange(wx0, wx1 + step, step)
    ys = np.arange(wy0, wy1 + step, step)
    free_pts = []
    grid_index = {}          # (ix, iy) -> index in free_pts
    for ix, x in enumerate(xs):
        for iy, y in enumerate(ys):
            if map_clearance(float(x), float(y)) >= clearance_m:
                idx = len(free_pts)
                free_pts.append((float(x), float(y)))
                grid_index[(ix, iy)] = idx
    free_pts = np.array(free_pts, dtype=np.float64)

    # helper to test edge clearance
    def edge_ok(p, q):
        return segment_clearance(p, q) >= clearance_m

    # indices for start / goal (added after free cells)
    start_idx = len(free_pts)
    goal_idx = start_idx + 1
    points = np.vstack([free_pts, start_xy, goal_xy])

    # pre‑compute neighbour offsets for 8‑connectivity
    neigh_offsets = [(dx, dy) for dx in (-1, 0, 1) for dy in (-1, 0, 1) if not (dx == 0 and dy == 0)]

    # neighbour generator
    def neighbors(idx):
        if idx == start_idx:
            # connect start to any free cell (and directly to goal) that is clear
            for i, pt in enumerate(free_pts):
                if edge_ok(start_xy, pt):
                    yield i
            if edge_ok(start_xy, goal_xy):
                yield goal_idx
        elif idx == goal_idx:
            for i, pt in enumerate(free_pts):
                if edge_ok(goal_xy, pt):
                    yield i
            # start already handled from start side
        else:
            # idx refers to a free cell
            ix = int(round((points[idx][0] - wx0) / step))
            iy = int(round((points[idx][1] - wy0) / step))
            for dx, dy in neigh_offsets:
                nkey = (ix + dx, iy + dy)
                nidx = grid_index.get(nkey)
                if nidx is not None:
                    if edge_ok(points[idx], points[nidx]):
                        yield nidx
            # also possible direct links to start / goal
            if edge_ok(points[idx], start_xy):
                yield start_idx
            if edge_ok(points[idx], goal_xy):
                yield goal_idx

    # A* search
    goal_point = points[goal_idx]
    open_set = [(0.0, 0.0, start_idx)]
    heapq.heapify(open_set)
    came_from = {}
    g_score = {start_idx: 0.0}
    closed = set()

    while open_set:
        _, cur_g, current = heapq.heappop(open_set)
        if current in closed:
            continue
        if current == goal_idx:
            # reconstruct path
            path_idx = [goal_idx]
            while path_idx[-1] != start_idx:
                path_idx.append(came_from[path_idx[-1]])
            path_idx.reverse()
            raw_path = [tuple(points[i]) for i in path_idx]
            # ---- simple path simplification (furthest‑visible vertices) ----
            simplified = [raw_path[0]]
            i = 0
            while i < len(raw_path) - 1:
                furthest = i + 1
                for j in range(len(raw_path) - 1, i, -1):
                    if edge_ok(raw_path[i], raw_path[j]):
                        furthest = j
                        break
                simplified.append(raw_path[furthest])
                i = furthest
            return simplified
        closed.add(current)
        for nb in neighbors(current):
            if nb in closed:
                continue
            tentative_g = cur_g + math.hypot(points[nb][0] - points[current][0],
                                            points[nb][1] - points[current][1])
            if nb not in g_score or tentative_g < g_score[nb] - 1e-12:
                g_score[nb] = tentative_g
                f = tentative_g + math.hypot(goal_point[0] - points[nb][0],
                                            goal_point[1] - points[nb][1])
                heapq.heappush(open_set, (f, tentative_g, nb))
                came_from[nb] = current
    # no path found
    return None


def lookahead_target(path, pose):
    """
    Returns a point on *path* that lies 0.3 – 2.0 m ahead of the robot's
    projection onto the path.  If the remaining path length from the
    projection is smaller than 0.3 m, the last path point (goal) is returned.
    The base will later guard the returned point.
    """
    # use the same projection routine the base employs
    proj = _base_loop_projection(path, pose[:2], _BASE_LOOP_ST["path_progress_s"])
    total_len = proj["total"]
    s = proj["s"]
    remaining = total_len - s
    if remaining < 0.3:
        target_s = total_len
    else:
        ahead = max(0.3, min(2.0, remaining))
        target_s = s + ahead
    return _base_loop_point_at_s(path, target_s)


def follow_cmd(pose, target_xy):
    """
    Pure pursuit style controller.
    - Distance error drives forward speed (capped at 0.3 m/s).
    - Heading error drives angular speed (capped at ±0.4 rad/s).
    - If heading error > 0.35 rad, forward speed is set to 0.
    Returns (v, w) before the base clips them.
    """
    import math
    dx = target_xy[0] - pose[0]
    dy = target_xy[1] - pose[1]
    dist = math.hypot(dx, dy)
    angle_to_target = math.atan2(dy, dx)
    e = angle_to_target - pose[2]
    e = math.atan2(math.sin(e), math.cos(e))          # wrap to [-π, π]

    if abs(e) > 0.35:
        v = 0.0
    else:
        v = min(0.3, 0.5 * dist + 0.1)

    w = max(-0.4, min(0.4, 1.5 * e))
    return v, w


def controller(t, pose, env): return _base_control_loop(t, pose, env)
# ========================= [END EDIT REGION] ===============================
```