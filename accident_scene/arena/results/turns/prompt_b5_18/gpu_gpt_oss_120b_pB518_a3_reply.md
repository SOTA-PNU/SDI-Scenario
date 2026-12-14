```python
# [EDIT REGION] mission controller - modify ONLY this block
# ===========================================================================

import math

# helper utilities
def wrap(a):
    """wrap angle to [-pi, pi]"""
    return math.atan2(math.sin(a), math.cos(a))


def clamp(v, lo, hi):
    return max(lo, min(hi, v))


# global state for path planning
_PATH = None          # list of (x, y) waypoints including start and goal
_WP_IDX = 1           # index of next waypoint to head for
_REPLAN = False       # flag to trigger replanning (e.g., if path becomes invalid)


def _plan_path(start_xy, goal_xy):
    """
    Simple incremental planner.
    Tries straight segment; if insufficient clearance, adds a detour point
    perpendicular to the line to the goal.  Repeats until a feasible polyline
    is found or a max iteration count is hit.
    """
    max_iters = 30
    step = 1.0          # detour offset distance (m)
    points = [start_xy]
    cur = start_xy

    for _ in range(max_iters):
        # direct segment clearance?
        if segment_clearance(cur, goal_xy) >= 0.5:
            points.append(goal_xy)
            break

        # direction to goal
        dx = goal_xy[0] - cur[0]
        dy = goal_xy[1] - cur[1]
        dist = math.hypot(dx, dy)
        if dist == 0:
            points.append(goal_xy)
            break

        # unit perpendicular vectors
        ux, uy = -dy / dist, dx / dist

        # try left and right detours
        candidates = []
        for sign in (1, -1):
            cand = (cur[0] + sign * ux * step, cur[1] + sign * uy * step)
            # both legs must be clear enough
            if (segment_clearance(cur, cand) >= 0.5 and
                    segment_clearance(cand, goal_xy) >= 0.5):
                clearance_sum = (segment_clearance(cur, cand) +
                                 segment_clearance(cand, goal_xy))
                candidates.append((cand, clearance_sum))

        # if none works, shrink step and retry once
        if not candidates:
            step_small = 0.5
            for sign in (1, -1):
                cand = (cur[0] + sign * ux * step_small,
                        cur[1] + sign * uy * step_small)
                if segment_clearance(cur, cand) >= 0.5:
                    candidates.append((cand,
                                      segment_clearance(cur, cand)))

        # no viable detour → give up and head straight anyway
        if not candidates:
            points.append(goal_xy)
            break

        # pick candidate with best clearance sum
        cand, _ = max(candidates, key=lambda x: x[1])
        points.append(cand)
        cur = cand

    else:
        # max iterations exceeded – just append goal
        points.append(goal_xy)

    # final validation
    chk = check_path(points)
    if chk["first_bad_segment"] is None and chk["min_gap_map"] >= 0.25:
        return points
    # if validation fails, fall back to direct line (will be handled by choose_command)
    return [start_xy, goal_xy]


def controller(t, pose, env):
    """Main controller: path planning + waypoint following with safety chooser."""
    global _PATH, _WP_IDX, _REPLAN

    # update debug timestamp
    _BASE_DBG_STATE["t"] = t

    # record pose history for tracking (handled outside)
    _BASE_POSES.append((t, pose[0], pose[1], pose[2]))
    while _BASE_POSES and t - _BASE_POSES[0][0] > 1.0:
        _BASE_POSES.pop(0)

    # ------------------------------------------------------------
    # 1) Path planning (once, or when replanning is needed)
    # ------------------------------------------------------------
    if _PATH is None or _REPLAN:
        start_xy = (pose[0], pose[1])
        goal_xy = (GOAL[0], GOAL[1])
        _PATH = _plan_path(start_xy, goal_xy)
        _WP_IDX = 1          # first waypoint after start
        _REPLAN = False
        print(f"DBG path planned with {len(_PATH)} points")

    # ------------------------------------------------------------
    # 2) Goal alignment / termination logic (as described in spec)
    # ------------------------------------------------------------
    x, y, yaw = pose
    goal_x, goal_y, goal_yaw = GOAL
    d_goal = math.hypot(goal_x - x, goal_y - y)

    if d_goal <= 0.5:
        # align yaw
        e_yaw = wrap(goal_yaw - yaw)
        if abs(e_yaw) > 0.15:
            v, w, _ = choose_command(
                0.0,
                clamp(1.5 * e_yaw, -0.4, 0.4),
                (goal_x, goal_y),
            )
            return v, w, False
        else:
            v, w, info = choose_command(0.0, 0.0, (goal_x, goal_y))
            # succeed only when chooser returns a true stop (v==w==0)
            if v == 0.0 and w == 0.0:
                return 0.0, 0.0, True
            return v, w, False

    # ------------------------------------------------------------
    # 3) Follow the planned waypoint path
    # ------------------------------------------------------------
    # advance waypoint index if we are close enough
    while _WP_IDX < len(_PATH):
        wp = _PATH[_WP_IDX]
        if math.hypot(wp[0] - x, wp[1] - y) <= 0.35:
            _WP_IDX += 1
        else:
            break

    # safety: if we ran out of waypoints, head directly to goal
    if _WP_IDX >= len(_PATH):
        target_xy = (goal_x, goal_y)
    else:
        target_xy = _PATH[_WP_IDX]

    # compute follow command (v_follow, w_follow) per spec
    dx = target_xy[0] - x
    dy = target_xy[1] - y
    dist = math.hypot(dx, dy)
    e = wrap(math.atan2(dy, dx) - yaw)

    if abs(e) > 0.35:
        v_follow = 0.0
        w_follow = clamp(1.5 * e, -0.4, 0.4)
    else:
        v_follow = min(0.3, 0.5 * dist + 0.1)
        w_follow = clamp(1.5 * e, -0.4, 0.4)

    # let the safety chooser decide the final command
    v, w, _ = choose_command(v_follow, w_follow, target_xy)

    return v, w, False


# ========================= [END EDIT REGION] ===============================
```