```python
# [EDIT REGION] mission controller - modify ONLY this block
# ===========================================================================

import heapq  # needed for A* search

# Global state
_path = None            # list of (x, y) waypoints from START to GOAL
_wp_idx = 0              # current waypoint index
_avoid_mode = False      # True while turning away from a dynamic obstacle
_avoid_start = 0.0       # time when avoidance started
_avoid_angle = 0.0       # desired turn angle during avoidance

# ----------------------------------------------------------------------
def wrap(a: float) -> float:
    """Wrap angle to [-pi, pi]."""
    return math.atan2(math.sin(a), math.cos(a))


def clamp(v: float, lo: float, hi: float) -> float:
    return max(lo, min(hi, v))


# ----------------------------------------------------------------------
def compute_path():
    """A* on a coarse grid, respecting a safety clearance."""
    # safety clearance (must be larger than the 1.1 m used in the verified runs)
    SAFE_MARGIN = 1.0          # meters
    RES = 0.2                  # grid resolution (m)

    # bounds (shrink a little to stay inside the arena)
    wx0, wx1, wy0, wy1 = WALLS
    min_x, max_x = wx0 + RES, wx1 - RES
    min_y, max_y = wy0 + RES, wy1 - RES

    # generate grid points
    xs = np.arange(min_x, max_x + RES, RES)
    ys = np.arange(min_y, max_y + RES, RES)

    # map from (ix, iy) to world coordinate (center of cell)
    def cell_center(ix, iy):
        return xs[ix], ys[iy]

    # pre‑compute which cells are free (clearance >= SAFE_MARGIN)
    free = {}
    for ix, x in enumerate(xs):
        for iy, y in enumerate(ys):
            free[(ix, iy)] = map_clearance(x, y) >= SAFE_MARGIN

    # locate start / goal cells
    sx, sy = START[0], START[1]
    gx, gy = GOAL[0], GOAL[1]
    start_cell = (int(round((sx - min_x) / RES)), int(round((sy - min_y) / RES)))
    goal_cell = (int(round((gx - min_x) / RES)), int(round((gy - min_y) / RES)))

    # A* search
    open_set = []
    heapq.heappush(open_set, (0.0, start_cell))
    came_from = {}
    g_score = {start_cell: 0.0}
    def heuristic(c):
        cx, cy = cell_center(*c)
        return math.hypot(cx - gx, cy - gy)

    while open_set:
        _, current = heapq.heappop(open_set)
        if current == goal_cell:
            break
        cx, cy = current
        # 8‑connected neighbours
        for dx in (-1, 0, 1):
            for dy in (-1, 0, 1):
                if dx == 0 and dy == 0:
                    continue
                nx, ny = cx + dx, cy + dy
                if (nx, ny) not in free or not free[(nx, ny)]:
                    continue
                tentative_g = g_score[current] + math.hypot(dx * RES, dy * RES)
                if (nx, ny) not in g_score or tentative_g < g_score[(nx, ny)]:
                    g_score[(nx, ny)] = tentative_g
                    f = tentative_g + heuristic((nx, ny))
                    heapq.heappush(open_set, (f, (nx, ny)))
                    came_from[(nx, ny)] = current

    # reconstruct path
    if goal_cell not in came_from:
        # no path found – fall back to straight line (will be handled later)
        return [(sx, sy), (gx, gy)]

    path_cells = []
    cur = goal_cell
    while cur != start_cell:
        path_cells.append(cur)
        cur = came_from[cur]
    path_cells.append(start_cell)
    path_cells.reverse()

    # convert to world coordinates
    path = [cell_center(ix, iy) for (ix, iy) in path_cells]
    # ensure final point is exactly GOAL
    path[-1] = (gx, gy)
    return path


# ----------------------------------------------------------------------
def controller(t, pose, env):
    """
    Follow a pre‑computed safe path while reacting to unmapped (dynamic) obstacles.
    """
    global _path, _wp_idx, _avoid_mode, _avoid_start, _avoid_angle

    x, y, yaw = pose

    # ------------------------------------------------------------------
    # 1) initialise / recompute static path once
    if _path is None:
        _path = compute_path()
        _wp_idx = 0
        print("DBG", f"t={t:.2f}", "path_len=", len(_path))

    # ------------------------------------------------------------------
    # 2) sense dynamic obstacles
    # combine front and back 2‑D lidar, transform to world, keep only unmapped points
    pts_front = lidar2d_points("front")
    pts_back = lidar2d_points("back")
    if pts_front.size or pts_back.size:
        pts = np.vstack([pts_front, pts_back])
        pts_world = to_world(pts, pose)
        dyn_pts = unmapped_points(pts_world, margin=0.1)   # points not belonging to the map
    else:
        dyn_pts = np.zeros((0, 3))

    # distance / angle of each dynamic point relative to robot centre
    if dyn_pts.shape[0]:
        rel = dyn_pts[:, :2] - np.array([x, y])
        dists = np.linalg.norm(rel, axis=1)
        angles = np.arctan2(rel[:, 1], rel[:, 0]) - yaw
        angles = np.vectorize(wrap)(angles)
    else:
        dists = np.array([])
        angles = np.array([])

    # ------------------------------------------------------------------
    # 3) dynamic avoidance logic
    DYN_THRESH = 0.8          # meters – start avoidance when something this close
    AVOID_TIME = 1.5          # seconds – give up avoidance after this time even if still seen

    if _avoid_mode:
        # stay in avoidance until timeout or obstacle cleared
        if t - _avoid_start > AVOID_TIME or not np.any((dists < DYN_THRESH) & (np.abs(angles) < math.radians(120))):
            _avoid_mode = False
        else:
            # turn away from the obstacle direction stored in _avoid_angle
            v = 0.0
            w = clamp(1.5 * _avoid_angle, -0.8, 0.8)
            print("DBG", f"t={t:.2f}", f"pose={pose}", "avoid", f"v={v:.2f}", f"w={w:.2f}")
            return v, w, False

    # If not already avoiding, check for a new obstacle
    if dists.size and np.any((dists < DYN_THRESH) & (np.abs(angles) < math.radians(120))):
        # pick the closest threatening point
        idx = np.argmin(dists)
        # direction opposite to the obstacle (turn away)
        _avoid_angle = wrap(math.atan2(-rel[idx, 1], -rel[idx, 0]) - yaw)
        _avoid_mode = True
        _avoid_start = t
        v = 0.0
        w = clamp(1.5 * _avoid_angle, -0.8, 0.8)
        print("DBG", f"t={t:.2f}", f"pose={pose}", "new_avoid", f"v={v:.2f}", f"w={w:.2f}")
        return v, w, False

    # ------------------------------------------------------------------
    # 4) normal path‑following (the proven pursuit method)
    # current waypoint
    tx, ty = _path[_wp_idx]

    # distance & heading error to waypoint
    dx, dy = tx - x, ty - y
    dist = math.hypot(dx, dy)
    e = wrap(math.atan2(dy, dx) - yaw)

    # waypoint progression
    if _wp_idx < len(_path) - 1 and dist < 0.35:
        _wp_idx += 1
        tx, ty = _path[_wp_idx]
        dx, dy = tx - x, ty - y
        dist = math.hypot(dx, dy)
        e = wrap(math.atan2(dy, dx) - yaw)

    # final alignment at GOAL
    if _wp_idx == len(_path) - 1:
        # close enough to start alignment phase
        if dist < 0.25:
            e = wrap(GOAL[2] - yaw)
            w = clamp(1.5 * e, -0.6, 0.6)
            v = 0.0
            if abs(e) < 0.05:
                print("DBG", f"t={t:.2f}", f"pose={pose}", "done")
                return 0.0, 0.0, True
            print("DBG", f"t={t:.2f}", f"pose={pose}", "align", f"v={v:.2f}", f"w={w:.2f}")
            return v, w, False

    # regular motion law
    if abs(e) > 0.35:
        v = 0.0
    else:
        v = min(0.6, 0.5 * dist + 0.1)
    w = clamp(1.5 * e, -0.8, 0.8)

    print("DBG", f"t={t:.2f}", f"pose={pose}", f"wp={_wp_idx}", f"dist={dist:.2f}",
          f"e={e:.2f}", f"dyn_pts={len(dyn_pts)}", f"v={v:.2f}", f"w={w:.2f}")

    return v, w, False


# ========================= [END EDIT REGION] ===============================
```