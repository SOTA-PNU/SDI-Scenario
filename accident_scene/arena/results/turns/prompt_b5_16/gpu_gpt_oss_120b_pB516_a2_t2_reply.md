```python
# [EDIT REGION] mission controller - modify ONLY this block
# ===========================================================================

import math
import numpy as np

# Global state
_path = None          # List of waypoints (x, y)
_path_idx = 0         # Current waypoint index

_GOAL_TOL = 0.25
_ALIGN_TOL = 0.05

def _plan_path():
    """Three‑point path: start → intermediate (‑5, 5) → goal.
    The intermediate waypoint steers the robot clear of the shelf near the
    start (around x ≈ ‑9, y ≈ ‑4) and provides a wide corridor before heading
    east to the goal. Static obstacles are still handled by `choose_command`.
    """
    intermediate = (-5.0, 5.0)
    return [START[:2], intermediate, GOAL[:2]]

def _debug_path(path):
    if not path:
        print("DBG path planning failed")
        return
    total_len = sum(math.hypot(path[i+1][0]-path[i][0], path[i+1][1]-path[i][1])
                    for i in range(len(path)-1))
    print(f"DBG path pts={len(path)} len={total_len:.2f}")

def controller(t, pose, env):
    global _path, _path_idx
    if _path is None:
        _path = _plan_path()
        _debug_path(_path)
        _path_idx = 0

    x, y, yaw = pose
    # Goal handling
    goal_dist = math.hypot(x - GOAL[0], y - GOAL[1])
    if goal_dist < _GOAL_TOL:
        e_yaw = math.atan2(math.sin(GOAL[2] - yaw), math.cos(GOAL[2] - yaw))
        if abs(e_yaw) < _ALIGN_TOL:
            v, w, info = choose_command(0.0, 0.0, GOAL[:2])
            done = (abs(v) < 1e-3 and abs(w) < 1e-3)
            return v, w, done
        else:
            v, w, info = choose_command(0.0, 0.0, GOAL[:2])
            return v, w, False

    # Advance waypoint if close enough
    while _path_idx < len(_path)-1:
        wp = _path[_path_idx]
        if math.hypot(x - wp[0], y - wp[1]) < 0.35:
            _path_idx += 1
        else:
            break
    target = _path[_path_idx]

    # Pure‑pursuit command (pre‑safety)
    dx = target[0] - x
    dy = target[1] - y
    dist = math.hypot(dx, dy)
    angle_err = math.atan2(dy, dx) - yaw
    angle_err = math.atan2(math.sin(angle_err), math.cos(angle_err))
    if abs(angle_err) > 0.35:
        v_cmd = 0.0
        w_cmd = max(-0.4, min(0.4, 1.5 * angle_err))
    else:
        v_cmd = min(0.3, 0.5 * dist + 0.1)
        w_cmd = max(-0.4, min(0.4, 1.5 * angle_err))

    # Moving‑object handling: stop if an object lies on the forward line segment
    objs = observed_objects()
    stop_due_to_obj = False
    for o in objs:
        dt = t - o['seen_t']
        ox = o['x'] + (o['vx'] if o['vel_ok'] else 0.0) * dt
        oy = o['y'] + (o['vy'] if o['vel_ok'] else 0.0) * dt
        vec_o = (ox - x, oy - y)
        d_o = math.hypot(*vec_o)
        if d_o > 6.0:          # ignore far objects
            continue
        proj = (dx * vec_o[0] + dy * vec_o[1]) / (dist + 1e-6)
        if 0.0 < proj < dist:
            lat = abs(dx * vec_o[1] - dy * vec_o[0]) / (dist + 1e-6)
            if lat < 0.5:      # within half‑metre of the line
                stop_due_to_obj = True
                print(f"DBG stop for moving obj id={o['id']} d={d_o:.2f} lat={lat:.2f} t={t:.2f}")
                break
    if stop_due_to_obj:
        v_cmd, w_cmd = 0.0, 0.0

    v, w, info = choose_command(v_cmd, w_cmd, target)
    return v, w, False

# ========================= [END EDIT REGION] ===============================
```