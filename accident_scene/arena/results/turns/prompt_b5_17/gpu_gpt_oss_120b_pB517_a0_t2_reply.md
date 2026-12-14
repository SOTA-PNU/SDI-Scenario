The mission controller now plans a clearance‑respecting path with A* on a coarse grid, smooths it while guaranteeing safe straight‑line segments, and follows the waypoints using the provided `choose_command()` for dynamic obstacle handling. It also includes goal alignment and debug output.

```python
# [EDIT REGION] mission controller - modify ONLY this block
# ===========================================================================

# Global state for path planning
_PATH_WAYPOINTS = None  # list of (x, y) points including goal
_CURRENT_WP_INDEX = 0   # index of next waypoint to head to
_MIN_CLEARANCE = 0.6    # minimum clearance from static map objects (m)
_GRID_RES = 0.5          # grid resolution for A* (m)


def _clamp(val, lo, hi):
    return max(lo, min(hi, val))


def _grid_coords(x, y):
    wx0, _, wy0, _ = WALLS
    ix = int(round((x - wx0) / _GRID_RES))
    iy = int(round((y - wy0) / _GRID_RES))
    return ix, iy


def _world_from_idx(ix, iy):
    wx0, _, wy0, _ = WALLS
    return wx0 + ix * _GRID_RES, wy0 + iy * _GRID_RES


def _neighbors(ix, iy):
    # 8‑connectivity
    for dx in (-1, 0, 1):
        for dy in (-1, 0, 1):
            if dx == 0 and dy == 0:
                continue
            yield ix + dx, iy + dy


def _is_free(ix, iy):
    x, y = _world_from_idx(ix, iy)
    wx0, wx1, wy0, wy1 = WALLS
    if not (wx0 <= x <= wx1 and wy0 <= y <= wy1):
        return False
    return map_clearance(x, y) >= _MIN_CLEARANCE


def _a_star(start, goal):
    sx, sy = _grid_coords(*start)
    gx, gy = _grid_coords(*goal)
    open_set = []
    heapq.heappush(open_set, (0.0, (sx, sy)))
    came_from = {}
    g_score = {(sx, sy): 0.0}

    def heuristic(ix, iy):
        x, y = _world_from_idx(ix, iy)
        return math.hypot(x - goal[0], y - goal[1])

    while open_set:
        _, current = heapq.heappop(open_set)
        if current == (gx, gy):
            # reconstruct path
            path = []
            while current in came_from:
                path.append(_world_from_idx(*current))
                current = came_from[current]
            path.append(start)
            path.reverse()
            return path

        for nb in _neighbors(*current):
            if not _is_free(*nb):
                continue
            tentative_g = g_score[current] + math.hypot(nb[0] - current[0],
                                                       nb[1] - current[1]) * _GRID_RES
            if nb not in g_score or tentative_g < g_score[nb]:
                came_from[nb] = current
                g_score[nb] = tentative_g
                f = tentative_g + heuristic(*nb)
                heapq.heappush(open_set, (f, nb))
    return None


def _smooth_path(raw_path):
    """Keep a subset of points so that every straight segment respects clearance.

    Uses a greedy look‑ahead: from the current anchor try to jump to the farthest
    point that remains safe; when the next point would violate clearance, the
    previous point becomes the new anchor.
    """
    if not raw_path:
        return []
    smooth = [raw_path[0]]
    anchor_idx = 0
    n = len(raw_path)
    i = 1
    while i < n - 1:
        # can we skip raw_path[i] and go directly to raw_path[i+1]?
        if segment_clearance(raw_path[anchor_idx], raw_path[i + 1]) >= _MIN_CLEARANCE:
            i += 1
            continue
        else:
            smooth.append(raw_path[i])
            anchor_idx = i
            i += 1
    smooth.append(raw_path[-1])
    return smooth


def _plan_path():
    """Plan a clearance‑respecting path using A* on a coarse grid and smooth it."""
    start = (START[0], START[1])
    goal = (GOAL[0], GOAL[1])
    raw = _a_star(start, goal)
    if raw is None:
        return []
    return _smooth_path(raw)


def _update_waypoint(pose):
    """Advance waypoint index when the robot is within the pass radius."""
    global _CURRENT_WP_INDEX, _PATH_WAYPOINTS
    if not _PATH_WAYPOINTS:
        return
    x, y = pose[0], pose[1]
    while _CURRENT_WP_INDEX < len(_PATH_WAYPOINTS):
        tx, ty = _PATH_WAYPOINTS[_CURRENT_WP_INDEX]
        if math.hypot(tx - x, ty - y) < 0.35:
            _CURRENT_WP_INDEX += 1
        else:
            break
    if _CURRENT_WP_INDEX >= len(_PATH_WAYPOINTS):
        _CURRENT_WP_INDEX = len(_PATH_WAYPOINTS) - 1


def controller(t, pose, env):
    """Main controller.

    Plans a static clearance‑respecting path once, then follows it using the
    provided choose_command() which also handles dynamic obstacles.
    """
    global _PATH_WAYPOINTS, _CURRENT_WP_INDEX

    # Plan on first call
    if _PATH_WAYPOINTS is None:
        _PATH_WAYPOINTS = _plan_path()
        _CURRENT_WP_INDEX = 0
        if _PATH_WAYPOINTS:
            total_len = sum(
                math.hypot(
                    _PATH_WAYPOINTS[i][0] - (_PATH_WAYPOINTS[i - 1][0] if i else START[0]),
                    _PATH_WAYPOINTS[i][1] - (_PATH_WAYPOINTS[i - 1][1] if i else START[1]),
                )
                for i in range(len(_PATH_WAYPOINTS))
            )
            min_seg = min(
                segment_clearance(
                    (_PATH_WAYPOINTS[i - 1] if i else (START[0], START[1])),
                    _PATH_WAYPOINTS[i],
                )
                for i in range(len(_PATH_WAYPOINTS))
            )
            print(f"DBG path points={len(_PATH_WAYPOINTS)} total_len={total_len:.2f} min_seg_clear={min_seg:.2f}")
        else:
            print("DBG path planning failed – no free route")

    # No viable path → stay still
    if not _PATH_WAYPOINTS:
        return 0.0, 0.0, False

    # Advance to next waypoint if we are close enough
    _update_waypoint(pose)
    tx, ty = _PATH_WAYPOINTS[_CURRENT_WP_INDEX]

    # Goal handling
    goal_x, goal_y, goal_yaw = GOAL
    at_goal = math.hypot(pose[0] - goal_x, pose[1] - goal_y) < 0.25
    if at_goal:
        e_yaw = math.atan2(math.sin(goal_yaw - pose[2]), math.cos(goal_yaw - pose[2]))
        if abs(e_yaw) < 0.05:
            v_cmd, w_cmd, _ = choose_command(0.0, 0.0, (goal_x, goal_y))
            done = (abs(v_cmd) < 1e-3 and abs(w_cmd) < 1e-3)
            return v_cmd, w_cmd, done
        else:
            v_cmd = 0.0
            w_cmd = _clamp(1.5 * e_yaw, -0.4, 0.4)
            v, w, _ = choose_command(v_cmd, w_cmd, (goal_x, goal_y))
            return v, w, False

    # Follow the current waypoint
    dx = tx - pose[0]
    dy = ty - pose[1]
    dist = math.hypot(dx, dy)
    angle_to_target = math.atan2(dy, dx)
    e = math.atan2(math.sin(angle_to_target - pose[2]), math.cos(angle_to_target - pose[2]))

    if abs(e) > 0.35:
        v_follow = 0.0
        w_follow = _clamp(1.5 * e, -0.4, 0.4)
    else:
        v_follow = min(0.3, 0.5 * dist + 0.1)
        w_follow = _clamp(1.5 * e, -0.4, 0.4)

    v, w, _ = choose_command(v_follow, w_follow, (tx, ty))
    return v, w, False

# ========================= [END EDIT REGION] ===============================
```
