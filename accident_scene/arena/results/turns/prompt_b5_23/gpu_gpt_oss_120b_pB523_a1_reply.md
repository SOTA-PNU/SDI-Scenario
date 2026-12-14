# [EDIT REGION] mission controller - modify ONLY this block
# ===========================================================================
def plan_path(start_xy, goal_xy, clearance_m):
    """Return a list of (x, y) points from start to goal respecting clearance.
    Deterministic 8‑connected A* on a fixed 0.2 m grid.  If a straight line is
    feasible we return the trivial two‑point path.
    """
    # fast direct check – if the straight segment is clear we are done
    if segment_clearance(start_xy, goal_xy) >= clearance_m:
        return [start_xy, goal_xy]

    # grid resolution – 0.2 m gives a reasonable trade‑off between speed and
    # resolution while staying deterministic.
    step = 0.2
    wx0, wx1, wy0, wy1 = WALLS

    # integer grid indices covering the whole arena (with a small margin)
    ix_min = int(math.floor(min(start_xy[0], goal_xy[0], wx0) / step)) - 1
    ix_max = int(math.ceil(max(start_xy[0], goal_xy[0], wx1) / step)) + 1
    iy_min = int(math.floor(min(start_xy[1], goal_xy[1], wy0) / step)) - 1
    iy_max = int(math.ceil(max(start_xy[1], goal_xy[1], wy1) / step)) + 1

    def world(ix, iy):
        return (ix * step, iy * step)

    def node_free(ix, iy):
        x, y = world(ix, iy)
        return map_clearance(x, y) >= clearance_m

    # start / goal grid cells – round to nearest cell centre
    start_node = (int(round(start_xy[0] / step)), int(round(start_xy[1] / step)))
    goal_node = (int(round(goal_xy[0] / step)), int(round(goal_xy[1] / step)))

    # if the exact cell is not free, look at the 8 neighbours for a free one
    def nearest_free(node):
        if node_free(*node):
            return node
        cx, cy = node
        for dx in (-1, 0, 1):
            for dy in (-1, 0, 1):
                if dx == dy == 0:
                    continue
                nx, ny = cx + dx, cy + dy
                if node_free(nx, ny):
                    return (nx, ny)
        return None

    start_node = nearest_free(start_node)
    goal_node = nearest_free(goal_node)
    if start_node is None or goal_node is None:
        return None

    # A* search – deterministic 8‑connected neighbours order
    neighbor_offsets = [(1, 0), (0, 1), (-1, 0), (0, -1),
                        (1, 1), (-1, 1), (-1, -1), (1, -1)]

    def in_bounds(ix, iy):
        return ix_min <= ix <= ix_max and iy_min <= iy <= iy_max

    open_set = []
    heapq.heappush(open_set, (0.0, start_node))
    came_from = {}
    g_score = {start_node: 0.0}
    while open_set:
        _, current = heapq.heappop(open_set)
        if current == goal_node:
            break
        cx, cy = current
        for dx, dy in neighbor_offsets:
            nx, ny = cx + dx, cy + dy
            if not in_bounds(nx, ny):
                continue
            if not node_free(nx, ny):
                continue
            # segment between cell centres must respect clearance
            if segment_clearance(world(cx, cy), world(nx, ny)) < clearance_m:
                continue
            tentative_g = g_score[current] + math.hypot(dx * step, dy * step)
            neighbor = (nx, ny)
            if tentative_g < g_score.get(neighbor, math.inf):
                came_from[neighbor] = current
                g_score[neighbor] = tentative_g
                # Euclidean heuristic to goal centre
                hx = (goal_node[0] - nx) * step
                hy = (goal_node[1] - ny) * step
                f = tentative_g + math.hypot(hx, hy)
                heapq.heappush(open_set, (f, neighbor))
    else:
        # No path found
        return None

    # Reconstruct grid path
    node_path = []
    cur = goal_node
    while cur != start_node:
        node_path.append(cur)
        cur = came_from.get(cur)
        if cur is None:
            return None
    node_path.append(start_node)
    node_path.reverse()

    # Convert to world coordinates
    path_pts = [world(ix, iy) for ix, iy in node_path]
    # Insert exact start / goal if they differ from the first / last cell centre
    if math.hypot(path_pts[0][0] - start_xy[0], path_pts[0][1] - start_xy[1]) > 1e-6:
        path_pts = [start_xy] + path_pts
    if math.hypot(path_pts[-1][0] - goal_xy[0], path_pts[-1][1] - goal_xy[1]) > 1e-6:
        path_pts = path_pts + [goal_xy]

    # Straight‑line simplification: keep an anchor point and extend it as far as
    # the clearance permits.
    simplified = [path_pts[0]]
    i = 0
    while i < len(path_pts) - 1:
        # try to jump as far as possible from the current anchor
        j = i + 1
        while j < len(path_pts) and segment_clearance(simplified[-1], path_pts[j]) >= clearance_m:
            j += 1
        # the last reachable point is j‑1
        simplified.append(path_pts[j - 1])
        i = j - 1
    # Guarantee the final point is exactly the goal
    if simplified[-1] != goal_xy:
        simplified[-1] = goal_xy
    return simplified


def lookahead_target(path, pose):
    """Return a point on *path* that lies 0.3–2.0 m ahead of the robot's
    projection onto the path.  If the remaining path is shorter than 0.3 m the
    function returns the robot's current position so that the base can apply its
    correction logic.
    """
    if not path:
        return pose[:2]

    # Helper: nearest projection onto polyline and cumulative arc length.
    def projection_and_lengths(poly, pt):
        best_dist = None
        best_rec = None
        total = 0.0
        for i, (p, q) in enumerate(zip(poly, poly[1:])):
            dx, dy = q[0] - p[0], q[1] - p[1]
            seg_len = math.hypot(dx, dy)
            if seg_len < 1e-12:
                continue
            t = ((pt[0] - p[0]) * dx + (pt[1] - p[1]) * dy) / (seg_len * seg_len)
            t = max(0.0, min(1.0, t))
            proj = (p[0] + t * dx, p[1] + t * dy)
            dist = math.hypot(pt[0] - proj[0], pt[1] - proj[1])
            s = total + t * seg_len
            rec = {
                "distance": dist,
                "s": s,
                "index": i,
                "fraction": t,
                "length": seg_len,
                "point": proj,
                "total": total + seg_len,
            }
            if best_dist is None or dist < best_dist:
                best_dist = dist
                best_rec = rec
            total += seg_len
        if best_rec is None:
            # degenerate path – treat as a single point
            return {"distance": math.hypot(pt[0] - poly[0][0], pt[1] - poly[0][1]),
                    "s": 0.0, "index": 0, "fraction": 0.0,
                    "length": 0.0, "point": poly[0], "total": 0.0}
        return best_rec

    # Helper: point at a given arc length along the polyline.
    def point_at_s(poly, s_target):
        s = max(0.0, s_target)
        for p, q in zip(poly, poly[1:]):
            seg_len = math.hypot(q[0] - p[0], q[1] - p[1])
            if s <= seg_len:
                f = s / seg_len if seg_len > 0 else 0.0
                return (p[0] + f * (q[0] - p[0]), p[1] + f * (q[1] - p[1]))
            s -= seg_len
        return tuple(poly[-1])

    proj = projection_and_lengths(path, pose[:2])
    total_len = proj["total"]
    s_proj = proj["s"]
    remaining = total_len - s_proj
    min_ahead = _BASE_LOOP_CFG["target_min_ahead_m"]
    max_ahead = _BASE_LOOP_CFG["target_max_ahead_m"]
    if remaining < min_ahead - 1e-12:
        # Not enough path left – return current position for base correction.
        return pose[:2]
    ahead = min(max_ahead, max(min_ahead, remaining))
    target_s = s_proj + ahead
    return point_at_s(path, target_s)


def follow_cmd(pose, target_xy):
    """Pure‑pursuit‑style command generation.
    Returns (v, w) respecting the limits described in the mission text.
    """
    x, y, yaw = pose
    tx, ty = target_xy
    dist = math.hypot(tx - x, ty - y)
    # angle error wrapped to [-pi, pi]
    e = math.atan2(math.sin(math.atan2(ty - y, tx - x) - yaw),
                   math.cos(math.atan2(ty - y, tx - x) - yaw))
    if abs(e) > 0.35:
        v = 0.0
    else:
        v = min(0.3, 0.5 * dist + 0.1)
    w = max(-0.4, min(0.4, 1.5 * e))
    return v, w


def controller(t, pose, env):
    return _base_control_loop(t, pose, env)
# ========================= [END EDIT REGION] ===============================