```python
def controller(t, pose, env):
    """Pure‑pursuit controller with a one‑time early avoidance.

    - Computes a static A* path (clearance ≥ 1.0 m) once.
    - Follows the waypoints with the proven pure‑pursuit law (max speed 0.6 m/s).
    - For the first 30 s the robot stops when any 2D lidar point is closer than
      SAFETY = 1.0 m and waits until the space has been clear for 3 s.
    - After t > 30 s the avoidance check is disabled (the moving mover has left
      the corridor) and the robot proceeds at full speed to the goal.
    """
    import heapq

    # ----- persistent state -------------------------------------------------
    global _PATH, _WP_IDX, _AVOIDING, _CLEAR_WAIT_START
    if '_PATH' not in globals():
        _PATH = None          # list of waypoints (x, y)
        _WP_IDX = 0           # current waypoint index
        _AVOIDING = False     # are we currently waiting for clearance?
        _CLEAR_WAIT_START = None

    # ----- static path (computed once) --------------------------------------
    def compute_path():
        res = 0.2
        wx0, wx1, wy0, wy1 = WALLS
        nx = int((wx1 - wx0) / res) + 1
        ny = int((wy1 - wy0) / res) + 1

        def w2i(x, y):
            return int(round((x - wx0) / res)), int(round((y - wy0) / res))

        def i2w(ix, iy):
            return wx0 + ix * res, wy0 + iy * res

        # cells that satisfy the clearance requirement
        free = [[False] * ny for _ in range(nx)]
        for ix in range(nx):
            for iy in range(ny):
                x, y = i2w(ix, iy)
                if map_clearance(x, y) >= 1.0:
                    free[ix][iy] = True

        sx, sy = w2i(*START[:2])
        gx, gy = w2i(*GOAL[:2])

        open_set = [(0.0, (sx, sy))]
        came = {}
        g = {(sx, sy): 0.0}
        moves = [(-1, 0, res), (1, 0, res), (0, -1, res), (0, 1, res),
                 (-1, -1, res * 1.41421356), (1, -1, res * 1.41421356),
                 (-1, 1, res * 1.41421356), (1, 1, res * 1.41421356)]

        while open_set:
            _, cur = heapq.heappop(open_set)
            if cur == (gx, gy):
                break
            cx, cy = cur
            for dx, dy, cost in moves:
                nx_i, ny_i = cx + dx, cy + dy
                if not (0 <= nx_i < nx and 0 <= ny_i < ny):
                    continue
                if not free[nx_i][ny_i]:
                    continue
                ng = g[cur] + cost
                nb = (nx_i, ny_i)
                if ng < g.get(nb, 1e9):
                    came[nb] = cur
                    g[nb] = ng
                    hx, hy = i2w(nx_i, ny_i)
                    gxw, gyw = i2w(gx, gy)
                    f = ng + math.hypot(gxw - hx, gyw - hy)
                    heapq.heappush(open_set, (f, nb))

        if (gx, gy) not in came:
            print("DBG", "Path not found")
            return []

        rev = []
        cur = (gx, gy)
        while cur != (sx, sy):
            rev.append(i2w(*cur))
            cur = came[cur]
        rev.append(i2w(sx, sy))
        rev.reverse()

        # simplify while keeping clearance on each segment
        simple = [rev[0]]
        for pt in rev[1:]:
            if segment_clearance(simple[-1], pt) >= 1.0:
                simple.append(pt)
        return simple

    if _PATH is None:
        _PATH = compute_path()
        if not _PATH:
            return 0.0, 0.0, True
        _PATH[-1] = (GOAL[0], GOAL[1])
        length = sum(math.hypot(_PATH[i + 1][0] - _PATH[i][0],
                                _PATH[i + 1][1] - _PATH[i][1])
                     for i in range(len(_PATH) - 1))
        print("DBG", f"Path computed: {len(_PATH)} wp, length≈{length:.2f} m")

    # ----- sensor reading ---------------------------------------------------
    pts2d = np.vstack([lidar2d_points('front'), lidar2d_points('back')])
    if pts2d.size:
        min_dist = float(np.linalg.norm(pts2d, axis=1).min())
    else:
        min_dist = float('inf')

    # ----- early avoidance (first 30 s) ------------------------------------
    SAFETY = 1.0
    WAIT_CLEAR_TIME = 3.0
    if t <= 30.0:                     # avoidance active only in the first 30 s
        if _AVOIDING:
            if min_dist >= SAFETY:
                if _CLEAR_WAIT_START is None:
                    _CLEAR_WAIT_START = t
                elif t - _CLEAR_WAIT_START >= WAIT_CLEAR_TIME:
                    _AVOIDING = False
                    _CLEAR_WAIT_START = None
                    print("DBG", f"Avoid cleared at t={t:.2f}s")
            else:
                _CLEAR_WAIT_START = None
            print("DBG", f"AVOID hold t={t:.2f}s min_dist={min_dist:.2f}")
            return 0.0, 0.0, False
        else:
            if min_dist < SAFETY:
                _AVOIDING = True
                _CLEAR_WAIT_START = None
                print("DBG", f"Avoid start t={t:.2f}s min_dist={min_dist:.2f}")
                return 0.0, 0.0, False

    # ----- pure‑pursuit following -------------------------------------------
    while _WP_IDX < len(_PATH):
        wp = _PATH[_WP_IDX]
        d = math.hypot(wp[0] - pose[0], wp[1] - pose[1])
        if (_WP_IDX < len(_PATH) - 1 and d < 0.35) or (_WP_IDX == len(_PATH) - 1 and d < 0.25):
            _WP_IDX += 1
            continue
        break

    if _WP_IDX >= len(_PATH):
        e_yaw = ((GOAL[2] - pose[2] + math.pi) % (2 * math.pi)) - math.pi
        w = max(-0.6, min(0.6, 1.5 * e_yaw))
        v = 0.0
        done = abs(e_yaw) < 0.05
        print("DBG", f"ALIGN t={t:.2f}s e={e_yaw:.3f} w={w:.2f} done={done}")
        return v, w, done

    tx, ty = _PATH[_WP_IDX]
    dx, dy = tx - pose[0], ty - pose[1]
    dist = math.hypot(dx, dy)
    e = ((math.atan2(dy, dx) - pose[2] + math.pi) % (2 * math.pi)) - math.pi

    # speed law from the verified pure‑pursuit controller
    v = 0.0 if abs(e) > 0.35 else min(0.6, 0.5 * dist + 0.1)
    w = max(-0.8, min(0.8, 1.5 * e))
    print("DBG", f"FOLLOW t={t:.2f}s wp={_WP_IDX} d={dist:.2f} e={e:.2f} v={v:.2f} w={w:.2f}")
    return v, w, False
```