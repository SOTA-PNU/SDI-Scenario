```python
# [EDIT REGION] mission controller - modify ONLY this block
# ===========================================================================
_PLAN_POSE = None
_PATH = None
_REPLAN_PENDING = True
_PLAN_FAILED = True
_BLOCK_SINCE = None
_LAST_T = None
_NEXT_PLAN_T = 0.0
_AVOID_TURN_UNTIL = 0.0

# ---------------------------------------------------------------------------
# Helper utilities
# ---------------------------------------------------------------------------
def _wrap_angle(a):
    return math.atan2(math.sin(a), math.cos(a))


def _clamp(v, lo, hi):
    return max(lo, min(hi, v))


# ---------------------------------------------------------------------------
# Simple fallback L-shaped path (offset from walls)
# ---------------------------------------------------------------------------
def generate_fallback_path():
    sx, sy, _ = START
    gx, gy, _ = GOAL
    wx0, wx1, wy0, wy1 = WALLS
    margin = 0.8
    start_x = max(wx0 + margin, min(wx1 - margin, sx + margin))
    start_y = max(wy0 + margin, min(wy1 - margin, sy))
    mid_y = (sy + gy) / 2.0
    mid_y = max(wy0 + margin, min(wy1 - margin, mid_y))
    path = [
        (start_x, start_y),
        (start_x, mid_y),
        (gx - margin, mid_y),
        (gx - margin, gy - margin),
        (gx, gy),
    ]
    return path


# ---------------------------------------------------------------------------
# Look‑ahead target on path
# ---------------------------------------------------------------------------
def lookahead_target(path, pose):
    if not path or len(path) < 2:
        return None
    x, y, yaw = pose
    accum = 0.0
    for i in range(len(path) - 1):
        p = path[i]
        q = path[i + 1]
        seg_vec = (q[0] - p[0], q[1] - p[1])
        seg_len = math.hypot(*seg_vec)
        if seg_len == 0:
            continue
        t = ((x - p[0]) * seg_vec[0] + (y - p[1]) * seg_vec[1]) / (seg_len ** 2)
        t = max(0.0, min(1.0, t))
        proj = (p[0] + t * seg_vec[0], p[1] + t * seg_vec[1])
        dist_to_proj = math.hypot(x - proj[0], y - proj[1])
        accum += seg_len * t
        if dist_to_proj < 0.35:
            target = q
            if i == len(path) - 2:
                target = GOAL[:2]
            return target
        look_ahead = accum + 0.5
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
    return GOAL[:2]


# ---------------------------------------------------------------------------
# Pure‑pursuit follow command (no chooser)
# ---------------------------------------------------------------------------
def follow_cmd(pose, target):
    x, y, yaw = pose
    tx, ty = target
    dx = tx - x
    dy = ty - y
    dist = math.hypot(dx, dy)
    e = _wrap_angle(math.atan2(dy, dx) - yaw)
    if abs(e) > 0.35:
        v = 0.0
        w = _clamp(1.5 * e, -0.4, 0.4)
        return v, w
    v = min(0.3, 0.5 * dist + 0.1)
    w = _clamp(1.5 * e, -0.4, 0.4)
    return v, w


# ---------------------------------------------------------------------------
# Main controller
# ---------------------------------------------------------------------------
def controller(t, pose, env):
    global _PLAN_POSE, _PATH, _REPLAN_PENDING, _PLAN_FAILED, _BLOCK_SINCE, _LAST_T, _NEXT_PLAN_T, _AVOID_TURN_UNTIL
    _PLAN_POSE = pose
    _LAST_T = t
    x, y, yaw = pose
    d_goal = math.hypot(GOAL[0] - x, GOAL[1] - y)
    e_yaw = _wrap_angle(GOAL[2] - yaw)
    goal_mode = d_goal <= 0.5
    goal_stop = False
    if goal_mode:
        if abs(e_yaw) > 0.15:
            v_follow, w_follow = 0.0, _clamp(1.5 * e_yaw, -0.4, 0.4)
            goal_stop = False
        else:
            v_follow, w_follow = 0.0, 0.0
            goal_stop = True
        target_xy = GOAL[:2]
    else:
        if _REPLAN_PENDING:
            _PATH = generate_fallback_path()
            _PLAN_FAILED = False
            _REPLAN_PENDING = False
        target_xy = lookahead_target(_PATH, pose) if _PATH else None
        if target_xy is None:
            v_follow, w_follow = 0.0, 0.0
            target_xy = GOAL[:2]
        else:
            v_follow, w_follow = follow_cmd(pose, target_xy)
    # avoidance turn if stuck by map
    if t < _AVOID_TURN_UNTIL:
        v, w = 0.0, 0.4  # turn left slowly
        info = {"chosen": "turn_l"}
    else:
        v, w, info = choose_command(v_follow, w_follow, target_xy)
        if info["chosen"] == "stop" and info["candidates"]["follow"]["t_hit_map"] is not None:
            _AVOID_TURN_UNTIL = t + 1.0
            v, w = 0.0, 0.4
    done = goal_stop and v == 0.0 and w == 0.0
    return v, w, done
# ========================= [END EDIT REGION] ===============================
```