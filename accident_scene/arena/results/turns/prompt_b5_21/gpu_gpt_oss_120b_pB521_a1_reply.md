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

# ---------------------------------------------------------------------------
# Helper utilities
# ---------------------------------------------------------------------------
def _wrap_angle(a):
    """Wrap angle to [-π, π]."""
    return math.atan2(math.sin(a), math.cos(a))


def _clamp(v, lo, hi):
    return max(lo, min(hi, v))


def _grid_coords(x, y, res, mins):
    """Convert world (x,y) to integer grid coordinates."""
    ix = int((x - mins[0]) // res)
    iy = int((y - mins[1]) // res)
    return ix, iy


def _world_from_grid(ix, iy, res, mins):
    """Center world coordinate of a grid cell."""
    return mins[0] + (ix + 0.5) * res, mins[1] + (iy + 0.5) * res


def _neighbors(ix, iy):
    """8‑connected neighbor offsets."""
    for dx, dy, cost in ((1, 0, 1.0), (-1, 0, 1.0), (0, 1, 1.0), (0, -1, 1.0),
                         (1, 1, math.sqrt(2)), (1, -1, math.sqrt(2)),
                         (-1, 1, math.sqrt(2)), (-1, -1, math.sqrt(2))):
        yield ix + dx, iy + dy, cost


# ---------------------------------------------------------------------------
# Path planning (deterministic grid A*)
# ---------------------------------------------------------------------------
def plan_path():
    """
    현재 _PLAN_POSE 로부터 GOAL 까지 A* 로 경로를 찾고, segment_clearance 로
    직선 단순화 후 check_path 로 검증한다. 실패 시 여유를 감소시켜 재시도한다.
    반환값: [(x,y), ...] 혹은 None
    """
    global _PLAN_CLEARANCE, _PLAN_FAILED, _PATH, _REPLAN_PENDING, _NEXT_PLAN_T

    start = _PLAN_POSE
    sx, sy, _ = start
    gx, gy, _ = GOAL

    # 지도 경계
    wx0, wx1, wy0, wy1 = WALLS
    # 격자 해상도 (조정 가능)
    res = 0.2

    mins = (wx0, wy0)

    # 시작·목표 셀
    s_ix, s_iy = _grid_coords(sx, sy, res, mins)
    g_ix, g_iy = _grid_coords(gx, gy, res, mins)

    # A* 탐색
    open_set = []
    heapq.heappush(open_set, (0.0, (s_ix, s_iy)))
    came_from = {}
    g_score = {(s_ix, s_iy): 0.0}
    f_score = {(s_ix, s_iy): math.hypot(gx - sx, gy - sy)}

    # 탐색 제한: 최대 5000 셀 (안전망)
    max_iters = 5000
    iters = 0

    while open_set and iters < max_iters:
        _, current = heapq.heappop(open_set)
        iters += 1
        if current == (g_ix, g_iy):
            break

        cx, cy = current
        for nx, ny, move_cost in _neighbors(cx, cy):
            # 좌표가 지도 안에 있는가
            wx = mins[0] + (nx + 0.5) * res
            wy = mins[1] + (ny + 0.5) * res
            if not (wx0 <= wx <= wx1 and wy0 <= wy <= wy1):
                continue

            # 셀 중심 여유 검사
            if map_clearance(wx, wy) < _PLAN_CLEARANCE:
                continue

            # 현재 셀과 후보 셀 사이 직선 여유 검사
            if segment_clearance((cx * res + mins[0] + res * 0.5,
                                  cy * res + mins[1] + res * 0.5),
                                 (nx * res + mins[0] + res * 0.5,
                                  ny * res + mins[1] + res * 0.5)) < _PLAN_CLEARANCE:
                continue

            tentative_g = g_score[current] + move_cost
            neighbor = (nx, ny)
            if tentative_g < g_score.get(neighbor, math.inf):
                came_from[neighbor] = current
                g_score[neighbor] = tentative_g
                heuristic = math.hypot(gx - wx, gy - wy)
                f_score[neighbor] = tentative_g + heuristic
                heapq.heappush(open_set, (f_score[neighbor], neighbor))

    # 재구성
    if (g_ix, g_iy) not in came_from and (g_ix, g_iy) != (s_ix, s_iy):
        # 실패: 여유를 감소시켜 재시도
        if _PLAN_CLEARANCE > 0.5:
            _PLAN_CLEARANCE = max(0.5, _PLAN_CLEARANCE - 0.1)
            _NEXT_PLAN_T = t + 0.5  # 잠시 지연 후 재시도
            _REPLAN_PENDING = True
            print(f"DBG planning failed, decreasing clearance to {_PLAN_CLEARANCE:.2f}")
        else:
            _PLAN_FAILED = True
        return None

    # 경로 복원
    path_cells = [(g_ix, g_iy)]
    while path_cells[-1] != (s_ix, s_iy):
        path_cells.append(came_from[path_cells[-1]])
    path_cells.reverse()

    # 셀 중심을 좌표로 변환
    raw_path = [_world_from_grid(ix, iy, res, mins) for ix, iy in path_cells]

    # 직선 단순화 (anchor‑forward)
    simplified = []
    anchor = raw_path[0]
    simplified.append(anchor)
    i = 1
    while i < len(raw_path):
        # 가장 먼 점을 찾는다
        farthest = i
        for j in range(i, len(raw_path)):
            if segment_clearance(anchor, raw_path[j]) >= _PLAN_CLEARANCE:
                farthest = j
        anchor = raw_path[farthest]
        simplified.append(anchor)
        i = farthest + 1

    # 최종 검증
    chk = check_path(simplified, margin_m=0.25)
    if chk["min_gap_map"] >= 0.25 and chk["first_bad_segment"] is None:
        _PATH = simplified
        _PLAN_FAILED = False
        _REPLAN_PENDING = False
        print(f"DBG planning succeeded, path points={len(simplified)}")
        return simplified
    else:
        # 여유가 부족하면 감소 후 재시도
        if _PLAN_CLEARANCE > 0.5:
            _PLAN_CLEARANCE = max(0.5, _PLAN_CLEARANCE - 0.1)
            _NEXT_PLAN_T = t + 0.5
            _REPLAN_PENDING = True
            print(f"DBG path check failed, decreasing clearance to {_PLAN_CLEARANCE:.2f}")
        else:
            _PLAN_FAILED = True
        return None


# ---------------------------------------------------------------------------
# Look‑ahead target on the verified path
# ---------------------------------------------------------------------------
def lookahead_target(path, pose):
    """
    현재 pose 에서 앞쪽에 있는 첫 번째 경유점을 반환한다.
    경로를 따라 진행하면서 현재 위치와 가장 가까운 구간을 찾고,
    그 구간 뒤쪽 0.5 m 정도 앞을 목표점으로 잡는다.
    """
    if not path or len(path) < 2:
        return None

    x, y, yaw = pose
    # 현재 위치를 경로에 투영하고 진행 거리 누적
    accum = 0.0
    for i in range(len(path) - 1):
        p = path[i]
        q = path[i + 1]
        # 점-선 거리 투영
        seg_vec = (q[0] - p[0], q[1] - p[1])
        seg_len = math.hypot(*seg_vec)
        if seg_len == 0:
            continue
        # 파라미터 t of projection of robot onto segment
        t = ((x - p[0]) * seg_vec[0] + (y - p[1]) * seg_vec[1]) / (seg_len ** 2)
        t = max(0.0, min(1.0, t))
        proj = (p[0] + t * seg_vec[0], p[1] + t * seg_vec[1])
        # 거리 현재 위치와 투영점
        dist_to_proj = math.hypot(x - proj[0], y - proj[1])
        # 진행 거리까지의 누적 길이
        accum += seg_len * t
        # 만약 로봇이 아직 이 구간 앞에 있으면, 목표는 구간 끝점 혹은 0.5 m 앞
        if dist_to_proj < 0.35:
            # 로봇이 구간 안에 있거나 바로 앞에 있으면, 목표를 구간 끝점으로 잡는다
            target = q
            # 하지만 마지막 구간이면 GOAL 자체를 사용할 수 있다
            if i == len(path) - 2:
                target = GOAL[:2]
            return target
        # 누적 거리에 0.5 m을 더해서 목표를 앞쪽에 잡는다
        look_ahead = accum + 0.5
        # 찾아서 반환
        cur_len = 0.0
        for j in range(i, len(path) - 1):
            seg = (path[j], path[j + 1])
            seg_len = math.hypot(seg[1][0] - seg[0][0], seg[1][1] - seg[0][1])
            if cur_len + seg_len >= look_ahead:
                ratio = (look_ahead - cur_len) / seg_len
                tx = seg[0][0] + ratio * (seg[1][0] - seg[0][0])
                ty = seg[0][1] + ratio * (seg[1][1] - seg[0][1])
                return (tx, ty)
            cur_len += seg_len
    # 경로 끝에 도달했지만 아직 목표가 없으면 GOAL 사용
    return GOAL[:2]


# ---------------------------------------------------------------------------
# Pure‑pursuit like follow command (no chooser)
# ---------------------------------------------------------------------------
def follow_cmd(pose, target):
    """
    목표점 (tx, ty) 에 대한 전진·회전 명령을 계산한다.
    반환: (v_follow, w_follow)
    """
    x, y, yaw = pose
    tx, ty = target
    dx = tx - x
    dy = ty - y
    dist = math.hypot(dx, dy)
    e = _wrap_angle(math.atan2(dy, dx) - yaw)

    # 회전만 필요할 때
    if abs(e) > 0.35:
        v = 0.0
        w = _clamp(1.5 * e, -0.4, 0.4)
        return v, w

    # 전진
    v = min(0.3, 0.5 * dist + 0.1)
    w = _clamp(1.5 * e, -0.4, 0.4)
    return v, w


# ---------------------------------------------------------------------------
# Main controller
# ---------------------------------------------------------------------------
def controller(t, pose, env):
    global _PLAN_POSE, _PLAN_CLEARANCE, _PATH, _REPLAN_PENDING, _PLAN_FAILED
    global _BLOCK_SINCE, _LAST_T, _NEXT_PLAN_T

    _PLAN_POSE = pose
    x, y, yaw = pose

    # 목표와 현재 거리·방향
    d_goal = math.hypot(GOAL[0] - x, GOAL[1] - y)
    e_yaw = _wrap_angle(GOAL[2] - yaw)

    # 목표 근접 여부
    goal_mode = d_goal <= 0.5
    goal_stop = False
    replan_now = False

    if goal_mode:
        # 정렬 단계
        if abs(e_yaw) > 0.15:
            v_follow, w_follow = 0.0, _clamp(1.5 * e_yaw, -0.4, 0.4)
            goal_stop = False
        else:
            v_follow, w_follow = 0.0, 0.0
            goal_stop = True
        target_xy = GOAL[:2]
    else:
        # 경로 재계획 여부 판단
        if _REPLAN_PENDING or (_NEXT_PLAN_T and t >= _NEXT_PLAN_T):
            replan_now = True

        if replan_now:
            candidate_path = plan_path()
            if candidate_path is not None:
                _PATH = candidate_path
                _PLAN_FAILED = False
                _REPLAN_PENDING = False
            else:
                _PLAN_FAILED = True
                _REPLAN_PENDING = True
                _NEXT_PLAN_T = t + 0.5  # 짧게 재시도

        target_xy = None if _PLAN_FAILED else lookahead_target(_PATH, pose)

        if target_xy is None:
            # 경로가 없으면 정지하고 GOAL 로 정렬 시도
            v_follow, w_follow = 0.0, 0.0
            target_xy = GOAL[:2]
        else:
            v_follow, w_follow = follow_cmd(pose, target_xy)

    # 선택기 호출 (모든 판단을 여기서)
    v, w, info = choose_command(v_follow, w_follow, target_xy)

    # 연속 정지·지도 막힘 감지 → 재계획 트리거
    if info["chosen"] == "stop" and info["candidates"]["follow"]["t_hit_map"] is not None:
        # 지도 때문에 멈춤이 10 s 넘으면 여유를 늘려 재계획
        if _BLOCK_SINCE is None:
            _BLOCK_SINCE = t
        elif t - _BLOCK_SINCE > 10.0:
            _PLAN_CLEARANCE = min(1.0, _PLAN_CLEARANCE + 0.1)
            _REPLAN_PENDING = True
            _BLOCK_SINCE = None
    else:
        _BLOCK_SINCE = None

    done = goal_stop and v == 0.0 and w == 0.0
    return v, w, done
# ========================= [END EDIT REGION] ===============================
```