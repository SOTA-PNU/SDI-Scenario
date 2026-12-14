Update code with larger safety margin and longer horizon.
```python
# [EDIT REGION] mission controller - modify ONLY this block
# ===========================================================================

def controller(t, pose, env):
    """A* path planning with simple stop‑wait avoidance.
    The robot follows a static A* path while checking for static map clearance
    and predicted moving objects. If any risk is detected the robot stops (v=0,
    w=0) and waits until the risk disappears.
    """
    global _PATH, _PATH_IDX, _SAFE_CLEARANCE, _HORIZON_S, _DT, _ROBOT_RADIUS
    if t == 0.0:
        _SAFE_CLEARANCE = 0.5          # match narrow corridors
        _ROBOT_RADIUS = 0.6
        _HORIZON_S = 5.0               # longer look‑ahead for moving objects
        _DT = 1.0 / 60.0
        # ---------- A* planning ----------
        start = (pose[0], pose[1])
        goal = (GOAL[0], GOAL[1])
        res = 0.5
        x_min, x_max, y_min, y_max = WALLS
        def to_idx(p):
            return (int((p[0] - x_min) / res), int((p[1] - y_min) / res))
        def to_pt(idx):
            return (x_min + idx[0] * res + res / 2.0, y_min + idx[1] * res + res / 2.0)
        start_idx = to_idx(start)
        goal_idx = to_idx(goal)
        open_set = []
        heapq.heappush(open_set, (0.0, start_idx))
        came_from = {}
        g_score = {start_idx: 0.0}
        def heuristic(a, b):
            return math.hypot((a[0]-b[0])*res, (a[1]-b[1])*res)
        neigh = [(-1,0),(1,0),(0,-1),(0,1),(-1,-1),(-1,1),(1,-1),(1,1)]
        while open_set:
            _, cur = heapq.heappop(open_set)
            if cur == goal_idx:
                break
            for dx, dy in neigh:
                nxt = (cur[0]+dx, cur[1]+dy)
                if nxt[0] < 0 or nxt[1] < 0:
                    continue
                pt = to_pt(nxt)
                if not (x_min <= pt[0] <= x_max and y_min <= pt[1] <= y_max):
                    continue
                if map_clearance(pt[0], pt[1]) < _SAFE_CLEARANCE:
                    continue
                tentative = g_score[cur] + math.hypot(dx, dy) * res
                if nxt not in g_score or tentative < g_score[nxt]:
                    came_from[nxt] = cur
                    g_score[nxt] = tentative
                    f = tentative + heuristic(nxt, goal_idx)
                    heapq.heappush(open_set, (f, nxt))
        path = []
        if goal_idx in came_from:
            cur = goal_idx
            while cur != start_idx:
                path.append(to_pt(cur))
                cur = came_from[cur]
            path.append(start)
            path.reverse()
        else:
            path = [start, goal]
            print("DBG fallback to straight line")
        # ensure start is first
        if path and math.hypot(path[0][0]-start[0], path[0][1]-start[1]) > 1.0:
            path.reverse()
        # prune collinear points
        def prune(poly):
            if len(poly) <= 2:
                return poly
            pr = [poly[0]]
            for i in range(1, len(poly)-1):
                a, b, c = pr[-1], poly[i], poly[i+1]
                if abs((b[0]-a[0])*(c[1]-a[1]) - (b[1]-a[1])*(c[0]-a[0])) > 1e-3:
                    pr.append(b)
            pr.append(poly[-1])
            return pr
        _PATH = prune(path)
        _PATH_IDX = 0
        seg_mins = []
        for p, q in zip(_PATH[:-1], _PATH[1:]):
            seg_mins.append(segment_clearance(p, q))
        print(f"DBG path points:{len(_PATH)} min_seg_clear:{min(seg_mins) if seg_mins else 0:.2f}")

    # ------------------------------------------------
    # advance waypoint index if close enough
    while _PATH_IDX < len(_PATH) and math.hypot(pose[0]-_PATH[_PATH_IDX][0],
                                                pose[1]-_PATH[_PATH_IDX][1]) < 0.35:
        _PATH_IDX += 1
    if _PATH_IDX >= len(_PATH):
        # goal alignment
        e = math.atan2(GOAL[1]-pose[1], GOAL[0]-pose[0]) - pose[2]
        e = math.atan2(math.sin(e), math.cos(e))
        if abs(e) < 0.05:
            return 0.0, 0.0, True
        w = max(-0.4, min(0.4, 1.5*e))
        return 0.0, w, False

    # ------------------------------------------------
    tx, ty = _PATH[_PATH_IDX]
    dx, dy = tx-pose[0], ty-pose[1]
    dist = math.hypot(dx, dy)
    e = math.atan2(dy, dx) - pose[2]
    e = math.atan2(math.sin(e), math.cos(e))
    if abs(e) > 0.35:
        v_nom, w_nom = 0.0, max(-0.4, min(0.4, 1.5*e))
    else:
        v_nom = min(0.3, 0.5*dist + 0.1)
        w_nom = max(-0.4, min(0.4, 1.5*e))

    # ------------------------------------------------
    objs = observed_objects()
    pred_objs = []
    for o in objs:
        dt_seen = t - o['seen_t']
        def pos_at(dt, ox=o['x'], oy=o['y'], vx=o['vx'], vy=o['vy'], vel_ok=o['vel_ok']):
            if vel_ok:
                return (ox + vx*(dt+dt_seen), oy + vy*(dt+dt_seen))
            else:
                return (ox, oy)
        pred_objs.append((pos_at, o['radius']))

    # risk check along the segment (static + moving)
    extra_margin = 0.3  # additional safety buffer around robot & objects
    def segment_risk():
        steps = int(_HORIZON_S / 0.1)
        seg_len2 = dx*dx + dy*dy
        if seg_len2 == 0:
            return False
        for step in range(1, steps+1):
            t_f = step * 0.1
            # static map clearance at interpolated point
            cx = pose[0] + dx * (t_f/_HORIZON_S)
            cy = pose[1] + dy * (t_f/_HORIZON_S)
            if map_clearance(cx, cy) < _SAFE_CLEARANCE:
                return True
            for pos_func, rad in pred_objs:
                ox, oy = pos_func(t_f)
                if math.hypot(ox - cx, oy - cy) < (_ROBOT_RADIUS + rad + extra_margin):
                    return True
        return False

    need_avoid = segment_risk()

    # ------------------------------------------------
    if need_avoid:
        # stop and wait
        print(f"DBG t:{t:.2f} pose:{pose[:3]} need_avoid=True stop_wait")
        return 0.0, 0.0, False

    # ------------------------------------------------
    # choose safe command among candidates
    candidates = [
        (v_nom, w_nom, "nom"),
        (0.0, 0.0, "stop"),
        (0.2, 0.0, "slow_fwd"),
        (0.0, 0.3, "turn_left"),
        (0.0, -0.3, "turn_right"),
        (-0.2, 0.0, "back")
    ]

    def safe(v, w):
        steps = int(_HORIZON_S / _DT)
        x, y, yaw = pose
        for i in range(1, steps+1):
            yaw += w * _DT
            x += v * math.cos(yaw) * _DT
            y += v * math.sin(yaw) * _DT
            if map_clearance(x, y) < _SAFE_CLEARANCE:
                return False
            t_f = i * _DT
            for pos_func, rad in pred_objs:
                ox, oy = pos_func(t_f)
                if math.hypot(ox - x, oy - y) < (_ROBOT_RADIUS + rad + extra_margin):
                    return False
        return True

    safe_cmds = []
    for v, w, lab in candidates:
        if safe(v, w):
            disp_x = v * math.cos(pose[2] + w * _HORIZON_S/2) * _HORIZON_S
            disp_y = v * math.sin(pose[2] + w * _HORIZON_S/2) * _HORIZON_S
            prog = (disp_x*dx + disp_y*dy) / (dist + 1e-6)
            safe_cmds.append((prog, v, w, lab))

    if safe_cmds:
        _, v_sel, w_sel, sel_lab = max(safe_cmds, key=lambda x: x[0])
    else:
        v_sel, w_sel, sel_lab = 0.0, 0.0, "stop_all"

    print(f"DBG t:{t:.2f} pose:{pose[:3]} idx:{_PATH_IDX} cmd:{sel_lab} v:{v_sel:.2f} w:{w_sel:.2f} obs:{len(objs)} need_avoid:{need_avoid}")
    return v_sel, w_sel, False

# ========================= [END EDIT REGION] ===============================
```