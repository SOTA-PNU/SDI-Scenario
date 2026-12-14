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


def frange(start, stop, step):
    v = start
    while v <= stop:
        yield v
        v += step


def _grid_points(step=2.0, clearance=0.5):
    """Generate grid points inside the arena that satisfy map clearance."""
    wx0, wx1, wy0, wy1 = WALLS
    pts = []
    for x in frange(wx0 + clearance, wx1 - clearance, step):
        for y in frange(wy0 + clearance, wy1 - clearance, step):
            if map_clearance(x, y) >= clearance:
                pts.append((x, y))
    return pts


def _plan_path(start_xy, goal_xy):
    """
    Plan a clearance‑safe polyline using a simple grid graph and Dijkstra.
    Returns a list of (x, y) points from start to goal (including both).
    If planning fails, falls back to straight line.
    """
    # quick direct check
    if segment_clearance(start_xy, goal_xy) >= 0.5:
        return [start_xy, goal_xy]

    # build graph
    nodes = [start_xy, goal_xy] + _grid_points(step=2.0, clearance=0.5)
    # ensure all nodes satisfy clearance
    nodes = [p for p in nodes if map_clearance(p[0], p[1]) >= 0.5]
    idx_start, idx_goal = 0, 1
    N = len(nodes)
    adj = [[] for _ in range(N)]
    max_conn = 3.5  # max distance for an edge

    for i in range(N):
        xi, yi = nodes[i]
        for j in range(i + 1, N):
            xj, yj = nodes[j]
            d = math.hypot(xj - xi, yj - yi)
            if d > max_conn:
                continue
            if segment_clearance((xi, yi), (xj, yj)) >= 0.5:
                adj[i].append((j, d))
                adj[j].append((i, d))

    # Dijkstra
    dist = [math.inf] * N
    prev = [-1] * N
    dist[idx_start] = 0.0
    heap = [(0.0, idx_start)]
    while heap:
        d, u = heapq.heappop(heap)
        if d > dist[u]:
            continue
        if u == idx_goal:
            break
        for v, w in adj[u]:
            nd = d + w
            if nd < dist[v]:
                dist[v] = nd
                prev[v] = u
                heapq.heappush(heap, (nd, v))

    if dist[idx_goal] == math.inf:
        return [start_xy, goal_xy]

    # reconstruct path
    path = []
    cur = idx_goal
    while cur != -1:
        path.append(nodes[cur])
        cur = prev[cur]
    path.reverse()

    # final validation
    chk = check_path(path)
    if chk["first_bad_segment"] is None and chk["min_gap_map"] >= 0.25:
        return path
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
    # 2) Goal alignment / termination logic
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
    v, w, info = choose_command(v_follow, w_follow, target_xy)

    # if chooser stops us while we are far from target, trigger replanning
    if v == 0.0 and w == 0.0 and dist > 0.5:
        _REPLAN = True

    return v, w, False


# ========================= [END EDIT REGION] ===============================
```