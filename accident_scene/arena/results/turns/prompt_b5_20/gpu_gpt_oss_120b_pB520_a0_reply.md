```python
# [EDIT REGION] mission controller - modify ONLY this block
# ===========================================================================

import math

# Parameters
_SIDE_OFFSET = 0.6   # distance to side target when blocked (m)


def _maybe_replan(t, info):
    # placeholder for required function (unused in this simple version)
    pass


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

    # Compute nominal follow command towards goal
    dx = dxg
    dy = dyg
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
        # pick a side point 90° left of current heading
        side_angle = pose[2] + math.pi / 2
        side_target = (pose[0] + _SIDE_OFFSET * math.cos(side_angle),
                       pose[1] + _SIDE_OFFSET * math.sin(side_angle))
        # recompute command towards side target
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