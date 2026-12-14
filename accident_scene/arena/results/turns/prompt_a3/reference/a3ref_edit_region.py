# [EDIT REGION] mission controller - modify ONLY this block
# ===========================================================================
# Reference controller for prompt A-3 (REPORT.md 실험 12): the route and the
# control recipe the prompt gives, written out once to check them in Isaac.

_WAYPOINTS = [(-4.7, -7.3), (-3.7, 5.1), (0.7, 11.3), (2.3, 15.1), (GOAL[0], GOAL[1])]
_SWITCH_R = 0.35      # move on to the next waypoint inside this radius [m]
_TURN_ERR = 0.35      # turn in place while |heading error| exceeds this [rad]
_V_MAX, _W_MAX = 0.6, 0.8
_K_W = 1.5


def _wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


def controller(t, pose, env):
    x, y, yaw = pose
    i = getattr(controller, "i", 0)
    last = len(_WAYPOINTS) - 1
    tx, ty = _WAYPOINTS[i]
    dist = math.hypot(tx - x, ty - y)
    if i < last and dist < _SWITCH_R:
        controller.i = i = i + 1
        print("DBG wp", i, "t=%.1f" % t, "pose=(%.2f,%.2f)" % (x, y))
        tx, ty = _WAYPOINTS[i]
        dist = math.hypot(tx - x, ty - y)
    if i == last and (dist < 0.25 or getattr(controller, "aligning", False)):
        controller.aligning = True
        e = _wrap(GOAL[2] - yaw)
        if abs(e) < 0.05:
            return 0.0, 0.0, True
        return 0.0, max(-0.6, min(0.6, _K_W * e)), False
    e = _wrap(math.atan2(ty - y, tx - x) - yaw)
    w = max(-_W_MAX, min(_W_MAX, _K_W * e))
    if abs(e) > _TURN_ERR:
        return 0.0, w, False
    v = min(_V_MAX, 0.5 * dist + 0.1)
    return v, w, False


# ========================= [END EDIT REGION] ===============================
