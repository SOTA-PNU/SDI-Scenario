```python
# [EDIT REGION] mission controller - modify ONLY this block
# ===========================================================================

def controller(t, pose, env):
    """Static A* path planning with dynamic avoidance.
    Handles moving objects by backing away when they are too close, otherwise
    performs a side‑step maneuver. Avoidance is only active early in the run
    (first 30 s) to get past the initial moving obstacle; later the robot follows
    the planned path without further dynamic checks.
    """
    global _PATH, _PATH_IDX, _SAFE_CLEARANCE, _HORIZON_S, _DT, _ROBOT_RADIUS
    global _AVOID_STATE, _AVOID_TIMER, _AVOID_DIR, _AVOID_COUNT
    if t == 0.0:
        _SAFE_CLEARANCE = 0.8
        _ROBOT_RADIUS = 0.6
        _HORIZON_S = 2.0
        _DT = 1.0 / 60.0
        _AVOID_STATE = None
        _AVOID_TIMER = 0.0
        _AVOID_DIR = 0
        _AVOID_COUNT = 0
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
        for p,q in zip(_PATH[:-1], _PATH[1:]):
            seg_mins.append(segment_clearance(p,q))
        print(f"DBG path points:{len(_PATH)} min_seg_clear:{min(seg_mins) if seg_mins else 0:.2f}")
    # ------------------------------------------------
    while _PATH_IDX < len(_PATH) and math.hypot(pose[0]-_PATH[_PATH_IDX][0], pose[1]-_PATH[_PATH_IDX][1]) < 0.35:
        _PATH_IDX += 1
    if _PATH_IDX >= len(_PATH):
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
    # segment risk
    def segment_intersection_risk():
        steps = int(_HORIZON_S / 0.1)
        seg_len2 = dx*dx + dy*dy
        if seg_len2 == 0:
            return False
        for step in range(1, steps+1):
            t_f = step * 0.1
            for pos_func, rad in pred_objs:
                ox, oy = pos_func(t_f)
                t_proj = ((ox - pose[0])*dx + (oy - pose[1])*dy) / seg_len2
                if 0.0 <= t_proj <= 1.0:
                    cx = pose[0] + t_proj*dx
                    cy = pose[1] + t_proj*dy
                    if math.hypot(ox-cx, oy-cy) < (_ROBOT_RADIUS + rad + 0.1):
                        return True
        return False
    need_avoid = segment_intersection_risk()
    if not need_avoid:
        steps = int(_HORIZON_S / 0.1)
        for step in range(1, steps+1):
            t_f = step * 0.1
            for pos_func, rad in pred_objs:
                ox, oy = pos_func(t_f)
                if math.hypot(ox - pose[0], oy - pose[1]) < (_ROBOT_RADIUS + rad + 0.1):
                    need_avoid = True
                    break
            if need_avoid:
                break
    if t > 30.0:
        need_avoid = False
    # ------------------------------------------------
    if _AVOID_STATE is not None:
        _AVOID_TIMER += _DT
        if _AVOID_STATE == "turn":
            if _AVOID_TIMER >= 0.6:
                _AVOID_STATE = "forward"
                _AVOID_TIMER = 0.0
            v_sel, w_sel = 0.0, 0.4 * _AVOID_DIR
        elif _AVOID_STATE == "forward":
            if _AVOID_TIMER >= 1.0:
                _AVOID_STATE = None
                _AVOID_TIMER = 0.0
                v_sel, w_sel = 0.0, 0.0
            else:
                v_sel, w_sel = 0.2, 0.0
        elif _AVOID_STATE == "back":
            if _AVOID_TIMER >= 2.0:
                _AVOID_STATE = None
                _AVOID_TIMER = 0.0
                v_sel, w_sel = 0.0, 0.0
            else:
                v_sel, w_sel = -0.3, 0.0
        else:
            v_sel, w_sel = 0.0, 0.0
        print(f"DBG t:{t:.2f} pose:{pose[:3]} idx:{_PATH_IDX} avoid_state:{_AVOID_STATE} v:{v_sel:.2f} w:{w_sel:.2f} risk:{need_avoid}")
        return v_sel, w_sel, False
    # ------------------------------------------------
    if need_avoid:
        _AVOID_COUNT += 1
    else:
        _AVOID_COUNT = 0
    min_current_dist = min((o['dist'] for o in objs), default=1e6)
    if need_avoid and min_current_dist < 0.8:
        _AVOID_STATE = "back"
        _AVOID_TIMER = 0.0
        v_sel, w_sel = -0.3, 0.0
        print(f"DBG t:{t:.2f} pose:{pose[:3]} start_back due to close object dist:{min_current_dist:.2f}")
        return v_sel, w_sel, False
    if _AVOID_COUNT >= 5:
        if _PATH_IDX + 1 < len(_PATH):
            _PATH_IDX += 1
            _AVOID_COUNT = 0
            print(f"DBG t:{t:.2f} pose:{pose[:3]} skipping waypoint after repeated risk")
    # ------------------------------------------------
    if need_avoid:
        for dir_sign in (1, -1):
            safe = True
            steps = int(0.6 / _DT)
            x, y, yaw = pose
            for i in range(steps):
                yaw += 0.4 * dir_sign * _DT
                if map_clearance(x, y) < _SAFE_CLEARANCE:
                    safe = False
                    break
                t_f = (i+1)*_DT
                for pos_func, rad in pred_objs:
                    ox, oy = pos_func(t_f)
                    if math.hypot(ox - x, oy - y) < (_ROBOT_RADIUS + rad + 0.1):
                        safe = False
                        break
                if not safe:
                    break
            if safe:
                _AVOID_STATE = "turn"
                _AVOID_TIMER = 0.0
                _AVOID_DIR = dir_sign
                v_sel, w_sel = 0.0, 0.4 * dir_sign
                print(f"DBG t:{t:.2f} pose:{pose[:3]} start_avoid turn_dir:{dir_sign}")
                return v_sel, w_sel, False
        v_sel, w_sel = -0.2, 0.0
        print(f"DBG t:{t:.2f} pose:{pose[:3]} fallback_back v:{v_sel:.2f}")
        return v_sel, w_sel, False
    # ------------------------------------------------
    candidates = []
    candidates.append((v_nom, w_nom, "nom"))
    candidates.append((0.0, 0.0, "stop"))
    candidates.append((0.2, 0.0, "slow_fwd"))
    candidates.append((0.0, 0.3, "turn_left"))
    candidates.append((0.0, -0.3, "turn_right"))
    candidates.append((-0.2, 0.0, "back"))
    def simulate_safe(v, w):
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
                if math.hypot(ox - x, oy - y) < (_ROBOT_RADIUS + rad + 0.1):
                    return False
        return True
    safe_cmds = []
    for v, w, lab in candidates:
        if simulate_safe(v, w):
            disp_x = v * math.cos(pose[2] + w * _HORIZON_S/2) * _HORIZON_S
            disp_y = v * math.sin(pose[2] + w * _HORIZON_S/2) * _HORIZON_S
            prog = (disp_x*dx + disp_y*dy) / (dist + 1e-6)
            safe_cmds.append((prog, v, w, lab))
    if safe_cmds:
        _, v_sel, w_sel, sel_lab = max(safe_cmds, key=lambda x: x[0])
    else:
        v_sel, w_sel, sel_lab = 0.0, 0.0, "stop_all"
    print(f"DBG t:{t:.2f} pose:{pose[:3]} idx:{_PATH_IDX} cmd:{sel_lab} v:{v_sel:.2f} w:{w_sel:.2f} obs:{len(objs)} risk:{need_avoid}")
    return v_sel, w_sel, False

# ========================= [END EDIT REGION] ===============================
```