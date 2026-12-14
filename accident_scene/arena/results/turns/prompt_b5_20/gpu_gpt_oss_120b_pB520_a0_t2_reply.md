```python
# [EDIT REGION] mission controller - modify ONLY this block
# ===========================================================================

import math

# Parameters
_SIDE_OFFSET = 0.6          # side detour distance when static map blocks (m)
_BLOCK_DIST = 3.0           # distance threshold to consider a moving object blocking (m)
_BLOCK_ANGLE = math.radians(45)  # angular threshold for blocking (rad)

def _maybe_replan(t, info):
    # placeholder required by interface; not used in this version
    pass

def _moving_object_blocking(pose):
    """Return True if a tracked moving object is in front of the robot within
    _BLOCK_DIST and within _BLOCK_ANGLE of the heading.
    """
    for o in observed_objects():
        # distance from robot to object's surface (center minus radius)
        surface_dist = max(0.0, o['dist'] - o.get('radius', 0.0))
        if surface_dist < _BLOCK_DIST:
            dx = o['x'] - pose[0]
            dy = o['y'] - pose[1]
            ang = math.atan2(dy, dx) - pose[2]
            ang = math.atan2(math.sin(ang), math.cos(ang))
            if abs(ang) < _BLOCK_ANGLE:
                return True
    return False

def controller(t, pose, env):
    # Goal alignment / termination
    dxg, dyg = GOAL[0] - pose[0], GOAL[1] - pose[1]
    d_goal = math.hypot(dxg, dyg)
    e_yaw = math.atan2(math.sin(GOAL[2] - pose[2]), math.cos(GOAL[2] - pose[2]))
    if d_goal <= 0.5:
        if abs(e_yaw) > 0.15:
            v_f, w_f = 0.0, max(-0.4, min(0.4, 1.5 * e_yaw))
            v, w, info = choose_command(v_f, w_f, GOAL[:2])
            return v, w, False
        else:
            v, w, info = choose_command(0.0, 0.0, GOAL[:2])
            done = (abs(v) < 1e-6 and abs(w) < 1e-6)
            return v, w, done

    # If a moving object is directly ahead, stop and wait
    if _moving_object_blocking(pose):
        v_f, w_f = 0.0, 0.0
        v, w, info = choose_command(v_f, w_f, GOAL[:2])
        return v, w, False

    # Nominal follow command towards goal
    dx, dy = dxg, dyg
    dist = d_goal
    e = math.atan2(dy, dx) - pose[2]
    e = math.atan2(math.sin(e), math.cos(e))
    if abs(e) > 0.35:
        v_f, w_f = 0.0, max(-0.4, min(0.4, 1.5 * e))
    else:
        v_f = min(0.3, 0.5 * dist + 0.1)
        w_f = max(-0.4, min(0.4, 1.5 * e))
    v, w, info = choose_command(v_f, w_f, GOAL[:2])

    # If blocked by static map (stop due to map hit), try a side detour
    chosen = info.get('chosen')
    follow = info.get('candidates', {}).get('follow', {})
    if chosen == 'stop' and follow.get('t_hit_map') is not None:
        side_angle = pose[2] + math.pi / 2
        side_target = (pose[0] + _SIDE_OFFSET * math.cos(side_angle),
                       pose[1] + _SIDE_OFFSET * math.sin(side_angle))
        dxs = side_target[0] - pose[0]
        dys = side_target[1] - pose[1]
        es = math.atan2(dys, dxs) - pose[2]
        es = math.atan2(math.sin(es), math.cos(es))
        if abs(es) > 0.35:
            v_f_s, w_f_s = 0.0, max(-0.4, min(0.4, 1.5 * es))
        else:
            v_f_s = min(0.3, 0.5 * _SIDE_OFFSET + 0.1)
            w_f_s = max(-0.4, min(0.4, 1.5 * es))
        v, w, info = choose_command(v_f_s, w_f_s, side_target)

    return v, w, False

# ========================= [END EDIT REGION] ===============================
```