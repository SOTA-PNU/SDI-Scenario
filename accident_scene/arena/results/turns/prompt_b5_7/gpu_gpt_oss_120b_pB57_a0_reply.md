```python
def controller(t, pose, env):
    """Dynamic‑obstacle‑aware path‑following controller.

    - Computes a static clearance‑aware path once using A* on a coarse grid.
    - Follows the path with the proven pure‑pursuit law.
    - If a point not belonging to the static map (dynamic obstacle) is detected
      within a safety radius, the robot stops and turns away until the space is
      clear again.
    """
    import heapq
    import collections

    # ----------------------------------------------------------------------
    # Global state (kept across calls)
    # ----------------------------------------------------------------------
    global _PATH, _WP_IDX, _AVOIDING, _AVOID_T0

    # Initialise globals on first call
    if '_PATH' not in globals():
        _PATH = None          # list of waypoints (x, y)
        _WP_IDX = 0           # current waypoint index
        _AVOIDING = False     # are we currently avoiding a dynamic obstacle?
        _AVOID_T0 = 0.0       # time when avoidance started (for debugging)

    # ----------------------------------------------------------------------
    # Helper: compute static path (once)
    # ----------------------------------------------------------------------
    def compute_path():
        """A* on a 0.2 m grid, respecting a clearance of ≥1.0 m."""
        res = 0.2  # grid resolution (m)

        # bounding box of the arena (walls)
        wx0, wx1, wy0, wy1 = WALLS
        # grid extents
        nx = int((wx1 - wx0) / res) + 1
        ny = int((wy1 - wy0) / res) + 1

        def world_to_idx(x, y):
            ix = int(round((x - wx0) / res))
            iy = int(round((y - wy0) / res))
            return ix, iy

        def idx_to_world(ix, iy):
            return wx0 + ix * res, wy0 + iy * res

        # pre‑compute which cells are free (clearance ≥ 1.0 m)
        free = [[False] * ny for _ in range(nx)]
        for ix in range(nx):
            for iy in range(ny):
                x, y = idx_to_world(ix, iy)
                if map_clearance(x, y) >= 1.0:
                    free[ix][iy] = True

        start_ix, start_iy = world_to_idx(*START[:2])
        goal_ix, goal_iy = world_to_idx(*GOAL[:2])

        # A* search
        open_set = [(0.0, (start_ix, start_iy))]
        came_from = {}
        g_score = { (start_ix, start_iy): 0.0 }

        # 8‑connected moves
        moves = [(-1, 0, res), (1, 0, res), (0, -1, res), (0, 1, res),
                 (-1, -1, res * 1.41421356), (1, -1, res * 1.41421356),
                 (-1, 1, res * 1.41421356), (1, 1, res * 1.41421356)]

        while open_set:
            _, current = heapq.heappop(open_set)
            if current == (goal_ix, goal_iy):
                break
            cx, cy = current
            for dx, dy, cost in moves:
                nx_i, ny_i = cx + dx, cy + dy
                if not (0 <= nx_i < nx and 0 <= ny_i < ny):
                    continue
                if not free[nx_i][ny_i]:
                    continue
                tentative_g = g_score[current] + cost
                neighbor = (nx_i, ny_i)
                if tentative_g < g_score.get(neighbor, 1e9):
                    came_from[neighbor] = current
                    g_score[neighbor] = tentative_g
                    # heuristic = Euclidean distance in world coordinates
                    hx, hy = idx_to_world(nx_i, ny_i)
                    gx, gy = idx_to_world(goal_ix, goal_iy)
                    f = tentative_g + math.hypot(gx - hx, gy - hy)
                    heapq.heappush(open_set, (f, neighbor))

        # reconstruct path
        if (goal_ix, goal_iy) not in came_from:
            print("DBG", f"Path not found from {START[:2]} to {GOAL[:2]}")
            return []

        rev = []
        cur = (goal_ix, goal_iy)
        while cur != (start_ix, start_iy):
            rev.append(idx_to_world(*cur))
            cur = came_from[cur]
        rev.append(idx_to_world(start_ix, start_iy))
        rev.reverse()

        # simplify: keep points only when the straight segment stays safe
        simple = [rev[0]]
        for pt in rev[1:]:
            if segment_clearance(simple[-1], pt) >= 1.0:
                simple.append(pt)
        return simple

    # ----------------------------------------------------------------------
    # Compute static path once
    # ----------------------------------------------------------------------
    if _PATH is None:
        _PATH = compute_path()
        if not _PATH:
            # No viable path – stay still and report failure
            print("DBG", "No static path could be generated; aborting.")
            return 0.0, 0.0, True
        # Ensure the final waypoint is exactly GOAL position (ignoring yaw)
        _PATH[-1] = (GOAL[0], GOAL[1])
        print("DBG", f"Path computed: {len(_PATH)} waypoints, length≈{sum(math.hypot(_PATH[i+1][0]-_PATH[i][0], _PATH[i+1][1]-_PATH[i][1]) for i in range(len(_PATH)-1)):.2f} m")

    # ----------------------------------------------------------------------
    # Sensor processing – detect dynamic (unmapped) obstacles
    # ----------------------------------------------------------------------
    # Gather recent 2‑D lidar points
    pts2d = np.vstack([lidar2d_points('front'), lidar2d_points('back')])
    # Gather recent 3‑D lidar points, keep only mid‑height points (0.2–2.0 m)
    pts3d_raw = lidar3d_points()
    if pts3d_raw.size:
        pts3d = pts3d_raw[(pts3d_raw[:, 2] > 0.2) & (pts3d_raw[:, 2] < 2.0)][:, :2]  # keep x,y only
        pts = np.vstack([pts2d, pts3d]) if pts2d.size else pts3d
    else:
        pts = pts2d

    # Convert to world frame and keep only points that are not part of the static map
    dyn_world = unmapped_points(to_world(pts, pose), margin=0.1) if pts.size else np.zeros((0, 2))

    # Find the closest dynamic point (if any)
    if dyn_world.shape[0]:
        dists = np.linalg.norm(dyn_world[:, :2] - np.array(pose[:2]), axis=1)
        min_idx = int(np.argmin(dists))
        min_dist = float(dists[min_idx])
        nearest_pt = dyn_world[min_idx, :2]
    else:
        min_dist = float('inf')
        nearest_pt = None

    # ----------------------------------------------------------------------
    # Avoidance logic
    # ----------------------------------------------------------------------
    SAFETY_RADIUS = 0.8  # meters

    if min_dist < SAFETY_RADIUS:
        # We are too close to a dynamic obstacle – enter avoidance mode
        if not _AVOIDING:
            _AVOIDING = True
            _AVOID_T0 = t
            print("DBG", f"Avoidance start at t={t:.2f}s, nearest dyn obstacle at {min_dist:.2f} m")
        # Compute a turn‑away command
        dx = nearest_pt[0] - pose[0]
        dy = nearest_pt[1] - pose[1]
        ang_to_obs = math.atan2(dy, dx)
        ang_error = (pose[2] - ang_to_obs + math.pi) % (2 * math.pi) - math.pi  # turn opposite direction
        w = max(-0.8, min(0.8, 1.5 * ang_error))
        v = 0.0
        # stay in avoidance until the space clears
        print("DBG", f"AVOID t={t:.2f}s dist={min_dist:.2f} w={w:.2f}")
        return v, w, False
    else:
        if _AVOIDING:
            # Exited avoidance zone – resume path following
            _AVOIDING = False
            print("DBG", f"Avoidance cleared at t={t:.2f}s, resuming path")
        # ------------------------------------------------------------------
        # Normal path‑following (pure‑pursuit style)
        # ------------------------------------------------------------------
        # If we have reached the current waypoint, advance
        while _WP_IDX < len(_PATH):
            wp = _PATH[_WP_IDX]
            dist_to_wp = math.hypot(wp[0] - pose[0], wp[1] - pose[1])
            if (_WP_IDX < len(_PATH) - 1 and dist_to_wp < 0.35) or (_WP_IDX == len(_PATH) - 1 and dist_to_wp < 0.25):
                _WP_IDX += 1
                continue
            break

        # If all waypoints consumed, align to final yaw and finish
        if _WP_IDX >= len(_PATH):
            e_yaw = ((GOAL[2] - pose[2] + math.pi) % (2 * math.pi)) - math.pi
            w = max(-0.6, min(0.6, 1.5 * e_yaw))
            v = 0.0
            done = abs(e_yaw) < 0.05
            print("DBG", f"ALIGN t={t:.2f}s e_yaw={e_yaw:.3f} w={w:.2f} done={done}")
            return v, w, done

        # Pursue current waypoint
        tx, ty = _PATH[_WP_IDX]
        dx = tx - pose[0]
        dy = ty - pose[1]
        dist = math.hypot(dx, dy)
        e = ((math.atan2(dy, dx) - pose[2] + math.pi) % (2 * math.pi)) - math.pi

        if abs(e) > 0.35:
            v = 0.0
        else:
            v = min(0.6, 0.5 * dist + 0.1)

        w = max(-0.8, min(0.8, 1.5 * e))

        print("DBG", f"FOLLOW t={t:.2f}s wp_idx={_WP_IDX} dist={dist:.2f} e={e:.2f} v={v:.2f} w={w:.2f}")
        return v, w, False
```