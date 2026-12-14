# [EDIT REGION] mission controller - modify ONLY this block
# ===========================================================================

import math

# Global state
_GLOBAL_PATH = None          # List of (x, y) waypoints from START to GOAL
_PATH_IDX = 0                # Index of next waypoint to head to
_BLOCK_START = None          # Time when map blockage started


def _clamp(val, lo, hi):
    return max(lo, min(hi, val))


def _plan_path():
    """Plan a simple north‑then‑east corridor at a safe intermediate height."""
    global _GLOBAL_PATH, _PATH_IDX
    start = START[:2]
    goal = GOAL[:2]
    # Choose an intermediate y that is above the low boxes but below the upper racks.
    mid_y = 6.0
    path = [
        start,
        (start[0], mid_y),   # go north
        (goal[0], mid_y),    # go east
        goal,                # final approach
    ]
    _GLOBAL_PATH = path
    _PATH_IDX = 0
    print(f"DBG north‑then‑east path planned with {len(path)} points")
    return True


def _advance_index(pose):
    global _PATH_IDX
    if _GLOBAL_PATH is None:
        return
    while _PATH_IDX < len(_GLOBAL_PATH) - 1:
        wx, wy = _GLOBAL_PATH[_PATH_IDX]
        if math.hypot(pose[0] - wx, pose[1] - wy) < 0.2:
            _PATH_IDX += 1
        else:
            break


def controller(t, pose, env):
    global _GLOBAL_PATH, _PATH_IDX, _BLOCK_START
    _BASE_DBG_STATE["t"] = t
    if _GLOBAL_PATH is None:
        if not _plan_path():
            return 0.0, 0.0, False

    _advance_index(pose)
    target_xy = _GLOBAL_PATH[_PATH_IDX]

    # Goal alignment / stop handling
    d_goal = math.hypot(GOAL[0] - pose[0], GOAL[1] - pose[1])
    e_yaw = math.atan2(math.sin(GOAL[2] - pose[2]), math.cos(GOAL[2] - pose[2]))
    if d_goal <= 0.5:
        if abs(e_yaw) > 0.15:
            v, w, info = choose_command(0.0, _clamp(1.5 * e_yaw, -0.4, 0.4), GOAL[:2])
            return v, w, False
        else:
            v, w, info = choose_command(0.0, 0.0, GOAL[:2])
            done = (abs(v) < 1e-6 and abs(w) < 1e-6)
            return v, w, done

    # Follow waypoint
    dx = target_xy[0] - pose[0]
    dy = target_xy[1] - pose[1]
    dist = math.hypot(dx, dy)
    angle_to_target = math.atan2(dy, dx)
    e = math.atan2(math.sin(angle_to_target - pose[2]), math.cos(angle_to_target - pose[2]))
    if abs(e) > 0.35:
        v_follow = 0.0
        w_follow = _clamp(1.5 * e, -0.4, 0.4)
    else:
        v_follow = min(0.3, 0.5 * dist + 0.1)
        w_follow = _clamp(1.5 * e, -0.4, 0.4)

    v_cmd, w_cmd, info = choose_command(v_follow, w_follow, target_xy)

    # Replan if blocked >10 s
    blocked = (info.get('chosen') == 'stop' and
               info['candidates']['follow']['t_hit_map'] is not None)
    if blocked:
        if _BLOCK_START is None:
            _BLOCK_START = t
        elif t - _BLOCK_START > 10.0:
            print("DBG replanning after prolonged blockage")
            _plan_path()
            _BLOCK_START = None
    else:
        _BLOCK_START = None

    return v_cmd, w_cmd, False

# ========================= [END EDIT REGION] ===============================