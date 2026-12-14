```python
# [EDIT REGION] mission controller - modify ONLY this block
# ===========================================================================
_PLAN_POSE = None
_PLAN_CLEARANCE = 1.0  # 탐색 중심 여유(m); 검사 최소 기준은 0.5 m
_PATH = None
_REPLAN_PENDING = True
_PLAN_FAILED = True
_BLOCK_SINCE = None
_LAST_T = None
_NEXT_PLAN_T = 0.0

def plan_path():
    global _PLAN_CLEARANCE
    if _PLAN_POSE is None or len(_PLAN_POSE) != 3 or not all(math.isfinite(float(q)) for q in _PLAN_POSE):
        return None
    start_xy, goal_xy = tuple(_PLAN_POSE[:2]), tuple(GOAL[:2])
    if min(map_clearance(*start_xy), map_clearance(*goal_xy)) < 0.5 - 1e-12:
        return None

    def _search_path(center_clearance):
        # ------------------------------------------------------------
        # Deterministic grid A* search with fixed resolution.
        # ------------------------------------------------------------
        step = 0.2  # grid resolution (m)

        wx0, wx1, wy0, wy1 = WALLS
        ix_min = int(math.floor(wx0 / step))
        ix_max = int(math.ceil(wx1 / step))
        iy_min = int(math.floor(wy0 / step))
        iy_max = int(math.ceil(wy1 / step))

        def cell_ok(ix, iy):
            x = ix * step
            y = iy * step
            return map_clearance(x, y) >= center_clearance - 1e-12

        sx, sy = start_xy
        gx, gy = goal_xy
        s_ix = int(round(sx / step))
        s_iy = int(round(sy / step))
        g_ix = int(round(gx / step))
        g_iy = int(round(gy / step))

        open_set = []
        heapq.heappush(open_set, (0.0, (s_ix, s_iy)))
        came_from = {}
        g_score = {(s_ix, s_iy): 0.0}
        visited = set()

        while open_set:
            _, current = heapq.heappop(open_set)
            if current in visited:
                continue
            visited.add(current)

            if current == (g_ix, g_iy):
                # reconstruct path
                rev_path = []
                cur = current
                while cur != (s_ix, s_iy):
                    rev_path.append((cur[0] * step, cur[1] * step))
                    cur = came_from[cur]
                rev_path.append((s_ix * step, s_iy * step))
                path = list(reversed(rev_path))
                # replace first / last with exact start / goal
                path[0] = (sx, sy)
                path[-1] = (gx, gy)
                return path

            cx, cy = current
            for dx, dy in ((1, 0), (-1, 0), (0, 1), (0, -1),
                           (1, 1), (1, -1), (-1, 1), (-1, -1)):
                nx, ny = cx + dx, cy + dy
                if not (ix_min <= nx <= ix_max and iy_min <= ny <= iy_max):
                    continue
                if not cell_ok(nx, ny):
                    continue
                neighbor = (nx, ny)
                tentative_g = g_score[current] + math.hypot(dx * step, dy * step)
                if tentative_g + 1e-12 < g_score.get(neighbor, math.inf):
                    came_from[neighbor] = current
                    g_score[neighbor] = tentative_g
                    f = tentative_g + math.hypot((nx - g_ix) * step, (ny - g_iy) * step)
                    heapq.heappush(open_set, (f, neighbor))
        return None

    requested = min(2.0, max(0.5, float(_PLAN_CLEARANCE)))
    needs = [max(0.5, round(requested - 0.1 * i, 10)) for i in range(int(math.ceil((requested - 0.5) / 0.1)) + 1)]
    if needs[-1] != 0.5:
        needs.append(0.5)

    for need in dict.fromkeys(needs):  # 0.5 m 시도도 한 번뿐; 끝나면 반드시 반환
        if min(map_clearance(*start_xy), map_clearance(*goal_xy)) < need - 1e-12:
            continue
        candidate = _search_path(need)
        if candidate is None:
            continue
        try:
            path = [tuple(float(q) for q in point) for point in candidate]
            if len(path) < 2 or any(len(point) != 2 or not all(math.isfinite(q) for q in point) for point in path):
                continue
            if math.dist(path[0], start_xy) > 1e-9 or math.dist(path[-1], goal_xy) > 1e-9:
                continue
            checked = check_path(path)
            if (checked['first_bad_segment'] is None and checked['min_gap_map'] >= 0.25 - 1e-12
                    and all(segment_clearance(p, q) >= need - 1e-12 for p, q in zip(path, path[1:]))):
                _PLAN_CLEARANCE = need
                return path
        except (TypeError, ValueError, OverflowError):
            continue
    return None

def lookahead_target(path, pose):
    if not path or len(path) < 2:
        return None
    px, py = pose[0], pose[1]

    best_dist = math.inf
    best_proj = None
    best_seg_idx = None
    best_t = None

    for i in range(len(path) - 1):
        ax, ay = path[i]
        bx, by = path[i + 1]
        vx, vy = bx - ax, by - ay
        seg_len_sq = vx * vx + vy * vy
        if seg_len_sq == 0:
            continue
        t = ((px - ax) * vx + (py - ay) * vy) / seg_len_sq
        t_clamped = max(0.0, min(1.0, t))
        projx = ax + t_clamped * vx
        projy = ay + t_clamped * vy
        d = math.hypot(px - projx, py - projy)
        if d < best_dist:
            best_dist = d
            best_proj = (projx, projy)
            best_seg_idx = i
            best_t = t_clamped

    if best_proj is None:
        return None

    # Choose a forward point on the path
    if best_t < 1.0 - 1e-9:
        target = path[best_seg_idx + 1]
    else:
        # At the end of this segment; step to next if possible
        if best_seg_idx + 2 < len(path):
            target = path[best_seg_idx + 2]
        else:
            target = path[-1]

    # Rule: do not select the very first waypoint unless we are already very close
    if target == path[0]:
        if math.hypot(px - path[0][0], py - path[0][1]) > 0.2:
            return None

    # Ensure enough clearance from current pose to the target
    if segment_clearance((px, py), target) < 0.5 - 1e-12:
        return None

    return target

def follow_cmd(pose, target):
    dx = target[0] - pose[0]
    dy = target[1] - pose[1]
    dist = math.hypot(dx, dy)
    angle_to_target = math.atan2(dy, dx)
    e = math.atan2(math.sin(angle_to_target - pose[2]), math.cos(angle_to_target - pose[2]))
    if abs(e) > 0.35:
        v = 0.0
    else:
        v = min(0.3, 0.5 * dist + 0.1)
    w = max(-0.4, min(0.4, 1.5 * e))
    return v, w

def controller(t, pose, env):
    global _PLAN_POSE, _PLAN_CLEARANCE, _PATH, _REPLAN_PENDING, _PLAN_FAILED
    global _BLOCK_SINCE, _LAST_T, _NEXT_PLAN_T
    _PLAN_POSE = tuple(pose)
    if _LAST_T is not None and t < _LAST_T:
        _PATH, _REPLAN_PENDING, _PLAN_FAILED = None, True, True
        _BLOCK_SINCE, _NEXT_PLAN_T = None, t
    _LAST_T = t
    distance = math.hypot(pose[0] - GOAL[0], pose[1] - GOAL[1])
    yaw_error = math.atan2(math.sin(GOAL[2] - pose[2]), math.cos(GOAL[2] - pose[2]))
    goal_mode = distance <= 0.5
    goal_stop = goal_mode and abs(yaw_error) <= 0.15
    replan_now = (_REPLAN_PENDING or _PLAN_FAILED or _PATH is None) and t >= _NEXT_PLAN_T
    if goal_mode:
        v_follow = 0.0
        w_follow = 0.0 if goal_stop else max(-0.4, min(0.4, 1.5 * yaw_error))
        target = GOAL[:2]
    else:
        if replan_now:
            candidate_path = plan_path()
            checked = None if candidate_path is None else check_path(candidate_path)
            accepted = (checked is not None and checked['first_bad_segment'] is None
                        and checked['min_gap_map'] >= 0.25 - 1e-12
                        and math.dist(candidate_path[0], pose[:2]) <= 1e-9
                        and math.dist(candidate_path[-1], GOAL[:2]) <= 1e-9)
            _PATH = candidate_path if accepted else None
            _PLAN_FAILED, _REPLAN_PENDING = not accepted, not accepted
            _NEXT_PLAN_T = t + 1.0 if not accepted else t
            _BLOCK_SINCE = None
        target = None if _PLAN_FAILED else lookahead_target(_PATH, pose)
        if target is None:
            _PATH, _PLAN_FAILED, _REPLAN_PENDING = None, True, True
            _NEXT_PLAN_T = max(_NEXT_PLAN_T, t + 1.0) if replan_now else _NEXT_PLAN_T
            v_follow, w_follow, target = 0.0, 0.0, GOAL[:2]
        else:
            v_follow, w_follow = follow_cmd(pose, target)
    v, w, info = choose_command(v_follow, w_follow, target)
    blocked = (info['chosen'] == 'stop' and v == 0.0 and w == 0.0
               and info['candidates']['follow']['t_hit_map'] is not None)
    if blocked:
        if _BLOCK_SINCE is None:
            _BLOCK_SINCE = t
        elif t - _BLOCK_SINCE > 10.0:
            _REPLAN_PENDING = True
            _PLAN_CLEARANCE = min(2.0, _PLAN_CLEARANCE + 0.1)
            _NEXT_PLAN_T = t
            _BLOCK_SINCE = None
    else:
        _BLOCK_SINCE = None
    done = goal_stop and v == 0.0 and w == 0.0
    return v, w, done
# ========================= [END EDIT REGION] ===============================
```