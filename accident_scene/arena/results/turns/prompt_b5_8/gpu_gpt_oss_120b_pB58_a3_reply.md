Let's edit code accordingly.
def controller(t, pose, env):
    """A* path with fixed north offset and stop‑on‑close dynamic obstacle avoidance.

    The robot plans a static path (clearance 0.9 m) from the start, first moving
    2 m north to avoid the early arena mover.  Lidar points that are not part of
    the static map (via `unmapped_points`) are considered dynamic; when any such
    point is closer than `avoid_dist` the robot stops (v=0, w=0) until the area
    clears.  The reference waypoint‑following controller is used otherwise.
    """
    import math
    global _PATH, _PATH_IDX, _AVOIDING

    if t == 0.0:
        # Fixed north offset from start to get out of the mover’s initial zone
        sx, sy = START[0], START[1]
        start_offset = (sx, sy + 2.0)

        # ---- static A* planning ---------------------------------
        clearance_req = 0.9
        res = 0.5
        gx, gy = GOAL[0], GOAL[1]
        wx0, wx1, wy0, wy1 = WALLS

        def to_idx(x, y):
            return int(round((x - wx0) / res)), int(round((y - wy0) / res))

        def to_world_idx(ix, iy):
            return wx0 + ix * res, wy0 + iy * res

        start_i = to_idx(*start_offset)
        goal_i = to_idx(gx, gy)

        open_set = []
        heapq.heappush(open_set, (0.0, start_i))
        came_from = {}
        g_score = {start_i: 0.0}

        def heuristic(a, b):
            ax, ay = to_world_idx(*a)
            bx, by = to_world_idx(*b)
            return math.hypot(bx - ax, by - ay)

        neigh = [(-1, 0), (1, 0), (0, -1), (0, 1),
                 (-1, -1), (-1, 1), (1, -1), (1, 1)]

        while open_set:
            _, cur = heapq.heappop(open_set)
            if cur == goal_i:
                break
            cx, cy = cur
            for dx, dy in neigh:
                nx, ny = cx + dx, cy + dy
                wx, wy = to_world_idx(nx, ny)
                if not (wx0 <= wx <= wx1 and wy0 <= wy <= wy1):
                    continue
                if map_clearance(wx, wy) < clearance_req:
                    continue
                cur_wx, cur_wy = to_world_idx(cx, cy)
                if segment_clearance((cur_wx, cur_wy), (wx, wy)) < clearance_req:
                    continue
                tentative = g_score[cur] + math.hypot(dx * res, dy * res)
                nb = (nx, ny)
                if tentative < g_score.get(nb, float('inf')):
                    came_from[nb] = cur
                    g_score[nb] = tentative
                    f = tentative + heuristic(nb, goal_i)
                    heapq.heappush(open_set, (f, nb))

        path = []
        node = goal_i
        if node in came_from or node == start_i:
            while node != start_i:
                path.append(to_world_idx(*node))
                node = came_from.get(node, start_i)
            path.append(to_world_idx(*start_i))
            path.reverse()
        else:
            path = [start_offset, (gx, gy)]

        _PATH = [(sx, sy)] + path
        _PATH_IDX = 0
        _AVOIDING = False
        total_len = sum(
            math.hypot(_PATH[i + 1][0] - _PATH[i][0],
                       _PATH[i + 1][1] - _PATH[i][1])
            for i in range(len(_PATH) - 1)
        )
        min_seg = min(
            segment_clearance(_PATH[i], _PATH[i + 1])
            for i in range(len(_PATH) - 1)
        ) if len(_PATH) > 1 else float('inf')
        print(f"DBG path_points {len(_PATH)} total_len {total_len:.2f} min_clearance {min_seg:.2f}")

    # ---- sensor processing ---------------------------------------
    pts = []
    for which in ("front", "back"):
        p = lidar2d_points(which)
        if p.size:
            pts.append(p)
    pts_world = np.vstack(pts) if pts else np.zeros((0, 2))
    if pts_world.size:
        pts_world = to_world(pts_world, pose)

    # ---- dynamic obstacle detection (unmapped points) ------------
    avoid_dist = 1.0
    close = False
    if pts_world.shape[0]:
        unmapped = unmapped_points(pts_world, margin=0.2)
        if unmapped.shape[0]:
            d = np.hypot(unmapped[:, 0] - pose[0], unmapped[:, 1] - pose[1])
            if d.min() < avoid_dist:
                close = True

    # ---- avoidance handling: stop until clear --------------------
    if _AVOIDING:
        if not close:
            _AVOIDING = False
        else:
            print(f"DBG waiting for obstacle, min_dist {d.min():.2f}")
            return 0.0, 0.0, False
    if close:
        _AVOIDING = True
        print(f"DBG obstacle within {d.min():.2f} m, stopping")
        return 0.0, 0.0, False

    # ---- path following -----------------------------------------
    if _PATH_IDX >= len(_PATH):
        e = (GOAL[2] - pose[2] + math.pi) % (2 * math.pi) - math.pi
        w = max(-0.6, min(0.6, 1.5 * e))
        if abs(e) < 0.05:
            return 0.0, 0.0, True
        return 0.0, w, False

    tx, ty = _PATH[_PATH_IDX]
    dx, dy = tx - pose[0], ty - pose[1]
    dist = math.hypot(dx, dy)
    e = (math.atan2(dy, dx) - pose[2] + math.pi) % (2 * math.pi) - math.pi

    if _PATH_IDX < len(_PATH) - 1 and dist < 0.35:
        _PATH_IDX += 1
        tx, ty = _PATH[_PATH_IDX]
        dx, dy = tx - pose[0], ty - pose[1]
        dist = math.hypot(dx, dy)
        e = (math.atan2(dy, dx) - pose[2] + math.pi) % (2 * math.pi) - math.pi

    seg_clear = segment_clearance((pose[0], pose[1]), (tx, ty))
    if seg_clear < 0.9:
        v = 0.0
        w = max(-0.8, min(0.8, 1.5 * e))
        print(f"DBG safety stop, seg_clear {seg_clear:.2f}")
    else:
        if abs(e) > 0.35:
            v = 0.0
            w = max(-0.8, min(0.8, 1.5 * e))
        else:
            v = min(0.6, 0.5 * dist + 0.1)
            w = max(-0.8, min(0.8, 1.5 * e))

    print(f"DBG t {t:.2f} pose {pose[0]:.2f},{pose[1]:.2f},{pose[2]:.2f} "
          f"wp_idx {_PATH_IDX} dist {dist:.2f} e {e:.2f} v {v:.2f} w {w:.2f} "
          f"dyn_close {close}")
    return v, w, False