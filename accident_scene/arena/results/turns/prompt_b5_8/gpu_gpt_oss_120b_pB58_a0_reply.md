[EDIT REGION]
def controller(t, pose, env):
    """Path planning with static map and simple reactive avoidance using lidar."""
    # Global state stored as attributes of the function
    if not hasattr(controller, "initialized"):
        # ---------- configuration ----------
        controller.safe_clearance = 0.6      # min distance from static map (m)
        controller.avoid_radius = 0.8       # radius to consider moving obstacles (m)
        controller.grid_res = 0.25          # grid resolution for A* (m)
        controller.path = []                # list of (x, y) waypoints
        controller.way_idx = 0              # current waypoint index
        controller.avoid_mode = False       # flag for avoidance turn
        controller.initialized = True

    # ---------- one‑time path planning ----------
    if not controller.path:
        # Build coarse grid inside walls
        wx0, wx1, wy0, wy1 = WALLS
        xs = []
        x = wx0 + controller.grid_res * 0.5
        while x < wx1:
            xs.append(x)
            x += controller.grid_res
        ys = []
        y = wy0 + controller.grid_res * 0.5
        while y < wy1:
            ys.append(y)
            y += controller.grid_res

        # Free cells mask
        free = {}
        for i, gx in enumerate(xs):
            for j, gy in enumerate(ys):
                if map_clearance(gx, gy) >= controller.safe_clearance:
                    free[(i, j)] = (gx, gy)

        # A* search
        start_xy = (START[0], START[1])
        goal_xy = (GOAL[0], GOAL[1])

        def nearest_idx(pt):
            ix = int((pt[0] - wx0) // controller.grid_res)
            iy = int((pt[1] - wy0) // controller.grid_res)
            return (ix, iy)

        s_idx = nearest_idx(start_xy)
        g_idx = nearest_idx(goal_xy)

        # Ensure start/goal are in free cells
        if s_idx not in free:
            min_d, s_idx = 1e9, None
            for k in free:
                d = (xs[k[0]] - start_xy[0]) ** 2 + (ys[k[1]] - start_xy[1]) ** 2
                if d < min_d:
                    min_d, s_idx = d, k
        if g_idx not in free:
            min_d, g_idx = 1e9, None
            for k in free:
                d = (xs[k[0]] - goal_xy[0]) ** 2 + (ys[k[1]] - goal_xy[1]) ** 2
                if d < min_d:
                    min_d, g_idx = d, k

        neigh_offsets = [(-1, -1), (-1, 0), (-1, 1), (0, -1), (0, 1), (1, -1), (1, 0), (1, 1)]
        open_set = []
        heapq.heappush(open_set, (0.0, s_idx))
        came_from = {}
        g_score = {s_idx: 0.0}

        def heuristic(a, b):
            return math.hypot((a[0] - b[0]) * controller.grid_res,
                              (a[1] - b[1]) * controller.grid_res)

        while open_set:
            _, current = heapq.heappop(open_set)
            if current == g_idx:
                break
            for dx, dy in neigh_offsets:
                nb = (current[0] + dx, current[1] + dy)
                if nb not in free:
                    continue
                tentative_g = g_score[current] + math.hypot(dx, dy)
                if nb not in g_score or tentative_g < g_score[nb]:
                    came_from[nb] = current
                    g_score[nb] = tentative_g
                    f = tentative_g + heuristic(nb, g_idx)
                    heapq.heappush(open_set, (f, nb))

        # Reconstruct path
        if g_idx not in came_from:
            print("DBG", "[0] No path found")
            return 0.0, 0.0, False

        path_cells = []
        cur = g_idx
        while cur != s_idx:
            path_cells.append(cur)
            cur = came_from[cur]
        path_cells.append(s_idx)
        path_cells.reverse()

        raw_path = [(free[c][0], free[c][1]) for c in path_cells]

        # Prune collinear points
        pruned = []
        for pt in raw_path:
            if not pruned:
                pruned.append(pt)
                continue
            if len(pruned) >= 2:
                x1, y1 = pruned[-2]
                x2, y2 = pruned[-1]
                x3, y3 = pt
                if abs((y2 - y1) * (x3 - x2) - (x2 - x1) * (y3 - y2)) < 1e-3:
                    pruned[-1] = pt
                    continue
            pruned.append(pt)

        # Ensure final goal exactly matches GOAL xy
        pruned.append((GOAL[0], GOAL[1]))
        controller.path = pruned
        controller.way_idx = 0
        total_len = sum(math.hypot(pruned[i + 1][0] - pruned[i][0],
                                   pruned[i + 1][1] - pruned[i][1]) for i in range(len(pruned) - 1))
        print("DBG", f"[0] Path pts:{len(pruned)} length:{total_len:.2f}")

    # ---------- sensor based avoidance ----------
    # Gather recent lidar points, transform to world, keep only unmapped (moving) points
    pts_front = lidar2d_points("front")
    pts_back = lidar2d_points("back")
    if pts_front.size and pts_back.size:
        pts = np.vstack([pts_front, pts_back])
    else:
        pts = pts_front if pts_front.size else pts_back

    if pts.size:
        pts_world = to_world(pts, pose)
        moving_pts = unmapped_points(pts_world, margin=0.1)
    else:
        moving_pts = np.zeros((0, 2))

    # Check for close moving obstacles
    close = None
    if moving_pts.shape[0]:
        dists = np.hypot(moving_pts[:, 0] - pose[0], moving_pts[:, 1] - pose[1])
        mask = dists < controller.avoid_radius
        if np.any(mask):
            close = moving_pts[mask]

    # ---------- avoidance handling ----------
    if controller.avoid_mode:
        if close is None:
            controller.avoid_mode = False
        else:
            # Turn away from the nearest obstacle
            dx = close[:, 0].mean() - pose[0]
            dy = close[:, 1].mean() - pose[1]
            ang_to_obs = math.atan2(dy, dx)
            e = math.atan2(math.sin(pose[2] - ang_to_obs),
                           math.cos(pose[2] - ang_to_obs))
            w = max(-0.8, min(0.8, -1.5 * e))
            print("DBG", f"[A] Avoid turn e:{e:.2f} w:{w:.2f}")
            return 0.0, w, False

    if close is not None:
        controller.avoid_mode = True
        dx = close[:, 0].mean() - pose[0]
        dy = close[:, 1].mean() - pose[1]
        ang_to_obs = math.atan2(dy, dx)
        e = math.atan2(math.sin(pose[2] - ang_to_obs),
                       math.cos(pose[2] - ang_to_obs))
        w = max(-0.8, min(0.8, -1.5 * e))
        print("DBG", f"[A] Start avoid e:{e:.2f} w:{w:.2f}")
        return 0.0, w, False

    # ---------- follow planned waypoints ----------
    if controller.way_idx >= len(controller.path):
        # Goal reached, align yaw
        e = math.atan2(math.sin(GOAL[2] - pose[2]),
                       math.cos(GOAL[2] - pose[2]))
        w = max(-0.6, min(0.6, 1.5 * e))
        if abs(e) < 0.05:
            print("DBG", "[G] Goal reached and aligned")
            return 0.0, 0.0, True
        print("DBG", f"[G] Align e:{e:.2f} w:{w:.2f}")
        return 0.0, w, False

    tx, ty = controller.path[controller.way_idx]
    dx = tx - pose[0]
    dy = ty - pose[1]
    dist = math.hypot(dx, dy)

    if dist < 0.35:
        controller.way_idx += 1
        print("DBG", f"[W] Reached wp {controller.way_idx}/{len(controller.path)}")
        return 0.0, 0.0, False

    target_angle = math.atan2(dy, dx)
    e = math.atan2(math.sin(target_angle - pose[2]),
                   math.cos(target_angle - pose[2]))

    if abs(e) > 0.35:
        v = 0.0
    else:
        v = min(0.6, 0.5 * dist + 0.1)

    w = max(-0.8, min(0.8, 1.5 * e))
    print("DBG", f"[F] wp:{controller.way_idx} dist:{dist:.2f} e:{e:.2f} v:{v:.2f} w:{w:.2f}")
    return v, w, False
[/EDIT REGION]