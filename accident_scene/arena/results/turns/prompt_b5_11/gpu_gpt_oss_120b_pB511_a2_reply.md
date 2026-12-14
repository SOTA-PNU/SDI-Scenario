```python
# [EDIT REGION] mission controller - modify ONLY this block
# ===========================================================================

def controller(t, pose, env):
    """Static path planning + simple dynamic obstacle avoidance.
    Avoid moving objects by stopping and turning away until clear.
    """
    global _PATH, _WP_IDX, _DONE, _AVOIDING
    if t == 0.0:
        _PATH = None
        _WP_IDX = 0
        _DONE = False
        _AVOIDING = False

    def wrap(a):
        return math.atan2(math.sin(a), math.cos(a))
    def clamp(v, lo, hi):
        return max(lo, min(hi, v))

    # ---------- static path planning (once) ----------
    if _PATH is None:
        res = 0.5
        wx0, wx1, wy0, wy1 = WALLS
        margin = 0.2
        xs = [wx0 + margin + i * res for i in range(int((wx1 - wx0 - 2 * margin) / res) + 1)]
        ys = [wy0 + margin + i * res for i in range(int((wy1 - wy0 - 2 * margin) / res) + 1)]
        def idx_to_pt(ix, iy):
            return (xs[ix], ys[iy])
        sx, sy = pose[0], pose[1]
        gx, gy = GOAL[0], GOAL[1]
        def nearest_idx(x, y):
            ix = min(max(int(round((x - (wx0 + margin)) / res)), 0), len(xs)-1)
            iy = min(max(int(round((y - (wy0 + margin)) / res)), 0), len(ys)-1)
            return ix, iy
        s_ix, s_iy = nearest_idx(sx, sy)
        g_ix, g_iy = nearest_idx(gx, gy)
        frontier = []
        heapq.heappush(frontier, (0.0, (s_ix, s_iy)))
        came = {(s_ix, s_iy): None}
        cost = {(s_ix, s_iy): 0.0}
        min_clear = 1.0
        moves = [(-1,-1),(-1,0),(-1,1),(0,-1),(0,1),(1,-1),(1,0),(1,1)]
        while frontier:
            _, cur = heapq.heappop(frontier)
            if cur == (g_ix, g_iy):
                break
            cx, cy = cur
            for dx, dy in moves:
                nx, ny = cx+dx, cy+dy
                if not (0 <= nx < len(xs) and 0 <= ny < len(ys)):
                    continue
                p = idx_to_pt(cx, cy)
                q = idx_to_pt(nx, ny)
                if map_clearance(p[0], p[1]) < min_clear: continue
                if map_clearance(q[0], q[1]) < min_clear: continue
                if segment_clearance(p, q) < min_clear: continue
                newc = cost[cur] + math.hypot(q[0]-p[0], q[1]-p[1])
                nb = (nx, ny)
                if nb not in cost or newc < cost[nb]:
                    cost[nb] = newc
                    pr = newc + math.hypot(gx - q[0], gy - q[1])
                    heapq.heappush(frontier, (pr, nb))
                    came[nb] = cur
        if (g_ix, g_iy) not in came:
            print("DBG", "Path planning failed")
            _PATH = []
        else:
            rev = []
            cur = (g_ix, g_iy)
            while cur is not None:
                rev.append(idx_to_pt(*cur))
                cur = came[cur]
            _PATH = list(reversed(rev))
            _PATH.append((GOAL[0], GOAL[1]))
            total_len = sum(math.hypot(_PATH[i+1][0]-_PATH[i][0], _PATH[i+1][1]-_PATH[i][1]) for i in range(len(_PATH)-1))
            print("DBG", f"Path planning succeeded: {len(_PATH)} wp, length {total_len:.2f}")
        _WP_IDX = 0

    # ---------- dynamic obstacle detection ----------
    pts_f = lidar2d_points("front")
    pts_b = lidar2d_points("back")
    pts = np.vstack([pts_f, pts_b]) if pts_f.size and pts_b.size else (pts_f if pts_f.size else pts_b)
    moving_pts = np.zeros((0,3))
    if pts.size:
        world_pts = to_world(pts, pose)
        moving_pts = unmapped_points(world_pts, margin=0.2)
    danger = 0.8
    if moving_pts.shape[0]:
        dx = moving_pts[:,0] - pose[0]
        dy = moving_pts[:,1] - pose[1]
        dists = np.hypot(dx, dy)
        min_i = int(np.argmin(dists))
        min_dist = dists[min_i]
        if min_dist < danger:
            _AVOIDING = True
            angle_to = math.atan2(dy[min_i], dx[min_i])
            rel = wrap(angle_to - pose[2])
        else:
            if _AVOIDING and min_dist >= danger:
                _AVOIDING = False
    else:
        if _AVOIDING:
            _AVOIDING = False

    # ---------- waypoint tracking ----------
    if _DONE:
        return 0.0, 0.0, True
    if not _PATH:
        return 0.0, 0.0, False
    tx, ty = _PATH[_WP_IDX]
    x, y, yaw = pose
    dist = math.hypot(tx - x, ty - y)
    e = wrap(math.atan2(ty - y, tx - x) - yaw)
    if _WP_IDX < len(_PATH)-1 and dist < 0.35:
        _WP_IDX += 1
        tx, ty = _PATH[_WP_IDX]
        dist = math.hypot(tx - x, ty - y)
        e = wrap(math.atan2(ty - y, tx - x) - yaw)
    # final goal alignment
    if _WP_IDX == len(_PATH)-1:
        if dist < 0.25:
            e_goal = wrap(GOAL[2] - yaw)
            w = clamp(1.5*e_goal, -0.6, 0.6)
            if abs(e_goal) < 0.05:
                _DONE = True
                return 0.0, 0.0, True
            print(f"DBG t={t:.2f} pose=({x:.2f},{y:.2f},{yaw:.2f}) ALIGN e={e_goal:.2f} w={w:.2f}")
            return 0.0, w, False
    # avoidance overrides normal tracking
    if _AVOIDING:
        w = clamp(1.5 * rel, -0.8, 0.8)
        v = 0.0
        print(f"DBG t={t:.2f} pose=({x:.2f},{y:.2f},{yaw:.2f}) AVOID dist={min_dist:.2f} rel={rel:.2f} v={v:.2f} w={w:.2f}")
        return v, w, False
    # normal controller (as spec)
    if abs(e) > 0.35:
        v = 0.0
    else:
        v = min(0.6, 0.5*dist + 0.1)
    w = clamp(1.5*e, -0.8, 0.8)
    print(f"DBG t={t:.2f} pose=({x:.2f},{y:.2f},{yaw:.2f}) WP={_WP_IDX} dist={dist:.2f} e={e:.2f} v={v:.2f} w={w:.2f} mov_pts={moving_pts.shape[0]}")
    return v, w, False

# ========================= [END EDIT REGION] ===============================
```