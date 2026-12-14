```python
# [EDIT REGION] mission controller - modify ONLY this block
# ===========================================================================
_PLAN_POSE = None
_PLAN_CLEARANCE = 1.0  # 탐색 중심 여유(m); 검사 최소 기준은 0.5 m
_PATH = None
_PATH_IDX = 0
_REPLAN_PENDING = True
_PLAN_FAILED = True
_BLOCK_SINCE = None
_LAST_T = None
_NEXT_PLAN_T = 0.0

def _wrap(a):
    return math.atan2(math.sin(a), math.cos(a))

def _clamp(v, lo, hi):
    return max(lo, min(hi, v))

def plan_path():
    pose = _PLAN_POSE
    if pose is None:
        return None
    sx, sy, _ = pose
    gx, gy, _ = GOAL
    res = 0.5
    wx0, wx1, wy0, wy1 = WALLS
    min_x = wx0 + _PLAN_CLEARANCE
    max_x = wx1 - _PLAN_CLEARANCE
    min_y = wy0 + _PLAN_CLEARANCE
    max_y = wy1 - _PLAN_CLEARANCE
    def to_idx(x, y):
        ix = int(round((x - min_x) / res))
        iy = int(round((y - min_y) / res))
        return ix, iy
    def to_world(ix, iy):
        return min_x + ix * res, min_y + iy * res
    s_ix, s_iy = to_idx(sx, sy)
    g_ix, g_iy = to_idx(gx, gy)
    open_set = []
    heapq.heappush(open_set, (0.0, (s_ix, s_iy)))
    came_from = {}
    g_score = {(s_ix, s_iy): 0.0}
    neigh = [(1,0,1.0), (-1,0,1.0), (0,1,1.0), (0,-1,1.0),
             (1,1,math.sqrt(2)), (1,-1,math.sqrt(2)), (-1,1,math.sqrt(2)), (-1,-1,math.sqrt(2))]
    while open_set:
        _, current = heapq.heappop(open_set)
        if current == (g_ix, g_iy):
            path = []
            cur = current
            while cur != (s_ix, s_iy):
                path.append(to_world(*cur))
                cur = came_from[cur]
            path.append(to_world(s_ix, s_iy))
            path.reverse()
            cp = check_path(path, margin_m=0.25)
            if cp["min_gap_map"] >= 0.25 and cp["first_bad_segment"] is None:
                print(f"DBG plan_path success clearance={_PLAN_CLEARANCE:.2f} points={len(path)} start={path[0]} goal={path[-1]}")
                return path
            print(f"DBG plan_path fail check_path clearance={_PLAN_CLEARANCE:.2f}")
            return None
        cx, cy = current
        cx_w, cy_w = to_world(cx, cy)
        if map_clearance(cx_w, cy_w) < _PLAN_CLEARANCE:
            continue
        for dx, dy, cost in neigh:
            nx, ny = cx + dx, cy + dy
            if nx < 0 or ny < 0:
                continue
            nx_w, ny_w = to_world(nx, ny)
            if nx_w < min_x or nx_w > max_x or ny_w < min_y or ny_w > max_y:
                continue
            if map_clearance(nx_w, ny_w) < _PLAN_CLEARANCE:
                continue
            if segment_clearance((cx_w, cy_w), (nx_w, ny_w)) < _PLAN_CLEARANCE:
                continue
            tentative_g = g_score[current] + cost
            neighbor = (nx, ny)
            if tentative_g < g_score.get(neighbor, math.inf):
                came_from[neighbor] = current
                g_score[neighbor] = tentative_g
                h = math.hypot(nx_w - gx, ny_w - gy)
                f = tentative_g + h
                heapq.heappush(open_set, (f, neighbor))
    print(f"DBG plan_path no path clearance={_PLAN_CLEARANCE:.2f}")
    return None

def follow_cmd(pose, target):
    x, y, yaw = pose
    tx, ty = target
    dx, dy = tx - x, ty - y
    dist = math.hypot(dx, dy)
    e = _wrap(math.atan2(dy, dx) - yaw)
    if abs(e) > 0.35:
        v = 0.0
        w = _clamp(1.5 * e, -0.4, 0.4)
    else:
        v = min(0.3, 0.5 * dist + 0.1)
        w = _clamp(1.5 * e, -0.4, 0.4)
    return v, w

def controller(t, pose, env):
    global _PLAN_POSE, _PLAN_CLEARANCE, _PATH, _PATH_IDX, _REPLAN_PENDING, _PLAN_FAILED
    global _BLOCK_SINCE, _LAST_T, _NEXT_PLAN_T
    _PLAN_POSE = pose
    x, y, yaw = pose
    d_goal = math.hypot(GOAL[0] - x, GOAL[1] - y)
    e_yaw = _wrap(GOAL[2] - yaw)
    goal_mode = d_goal <= 0.5
    goal_stop = False
    if goal_mode:
        if abs(e_yaw) > 0.15:
            v_follow, w_follow = 0.0, _clamp(1.5 * e_yaw, -0.4, 0.4)
            target_xy = GOAL[:2]
        else:
            v_follow, w_follow = 0.0, 0.0
            target_xy = GOAL[:2]
            goal_stop = True
    else:
        replan_now = _REPLAN_PENDING or t >= _NEXT_PLAN_T
        if replan_now:
            while _PLAN_CLEARANCE >= 0.5:
                cand = plan_path()
                if cand is not None:
                    _PATH = cand
                    _PATH_IDX = 0
                    _PLAN_FAILED = False
                    _REPLAN_PENDING = False
                    _NEXT_PLAN_T = t + 5.0
                    break
                else:
                    _PLAN_CLEARANCE = max(0.5, _PLAN_CLEARANCE - 0.1)
            else:
                _PATH = None
                _PLAN_FAILED = True
                _REPLAN_PENDING = False
                _NEXT_PLAN_T = t + 3.0
        if _PATH is None or _PLAN_FAILED:
            v_follow, w_follow = 0.0, 0.0
            target_xy = GOAL[:2]
            _REPLAN_PENDING = True
            _NEXT_PLAN_T = t + 2.0
        else:
            while _PATH_IDX < len(_PATH) and math.hypot(x - _PATH[_PATH_IDX][0], y - _PATH[_PATH_IDX][1]) < 0.3:
                _PATH_IDX += 1
            if _PATH_IDX >= len(_PATH):
                target_xy = GOAL[:2]
            else:
                target_xy = _PATH[_PATH_IDX]
            if any(o['dist'] < 2.0 for o in observed_objects()):
                v_follow, w_follow = 0.0, 0.0
            else:
                v_follow, w_follow = follow_cmd(pose, target_xy)
    v, w, info = choose_command(v_follow, w_follow, target_xy)
    if info.get('chosen') == 'stop' and info['candidates']['follow']['t_hit_map'] is not None:
        if _BLOCK_SINCE is None:
            _BLOCK_SINCE = t
        elif t - _BLOCK_SINCE > 10.0:
            _PLAN_CLEARANCE = min(1.0, _PLAN_CLEARANCE + 0.2)
            _REPLAN_PENDING = True
            _NEXT_PLAN_T = t
            _BLOCK_SINCE = None
    else:
        _BLOCK_SINCE = None
    done = goal_stop and v == 0.0 and w == 0.0
    return v, w, done
# ========================= [END EDIT REGION] ===============================
```