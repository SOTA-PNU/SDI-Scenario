```python
# [EDIT REGION] mission controller - modify ONLY this block
# ===========================================================================

# Global state for the controller
_PATH_WAYPOINTS = []          # List of (x, y) points from START to GOAL
_CURRENT_IDX = 0              # Index of the next waypoint to head for
_PATH_COMPUTED = False        # Flag to avoid recomputing the path each step
_MIN_CLEARANCE = 0.6          # Minimum clearance (m) required from any static map object
_GRID_RES = 0.5               # Grid resolution (m) for the simple A* planner


def _grid_coords(x, y):
    """Convert world (x, y) to integer grid coordinates."""
    wx0, wx1, wy0, wy1 = WALLS
    ix = int(round((x - wx0) / _GRID_RES))
    iy = int(round((y - wy0) / _GRID_RES))
    return ix, iy


def _world_from_grid(ix, iy):
    """Convert integer grid coordinates back to world (x, y) (cell centre)."""
    wx0, _, wy0, _ = WALLS
    return wx0 + ix * _GRID_RES, wy0 + iy * _GRID_RES


def _neighbors(ix, iy):
    """Yield 8‑connected neighbour grid indices."""
    for dx in (-1, 0, 1):
        for dy in (-1, 0, 1):
            if dx == 0 and dy == 0:
                continue
            yield ix + dx, iy + dy


def _build_free_grid():
    """Create a set of grid cells that satisfy the clearance requirement."""
    wx0, wx1, wy0, wy1 = WALLS
    nx = int(round((wx1 - wx0) / _GRID_RES)) + 1
    ny = int(round((wy1 - wy0) / _GRID_RES)) + 1

    free = set()
    for ix in range(nx):
        for iy in range(ny):
            x, y = _world_from_grid(ix, iy)
            if map_clearance(x, y) >= _MIN_CLEARANCE:
                free.add((ix, iy))
    return free, nx, ny


def _astar(start_xy, goal_xy):
    """Simple A* on the clearance grid. Returns a list of world waypoints."""
    free, nx, ny = _build_free_grid()
    start_ix, start_iy = _grid_coords(*start_xy)
    goal_ix, goal_iy = _grid_coords(*goal_xy)

    # Ensure start / goal are in free space; if not, snap to nearest free cell
    if (start_ix, start_iy) not in free:
        # search outward until a free cell is found
        for r in range(1, 5):
            for dx in range(-r, r + 1):
                for dy in range(-r, r + 1):
                    cand = (start_ix + dx, start_iy + dy)
                    if cand in free:
                        start_ix, start_iy = cand
                        break
                else:
                    continue
                break
    if (goal_ix, goal_iy) not in free:
        for r in range(1, 5):
            for dx in range(-r, r + 1):
                for dy in range(-r, r + 1):
                    cand = (goal_ix + dx, goal_iy + dy)
                    if cand in free:
                        goal_ix, goal_iy = cand
                        break
                else:
                    continue
                break

    start = (start_ix, start_iy)
    goal = (goal_ix, goal_iy)

    # A* structures
    open_set = []
    heapq.heappush(open_set, (0.0, start))
    came_from = {}
    g_score = {start: 0.0}
    f_score = {start: math.hypot((goal_ix - start_ix) * _GRID_RES,
                                 (goal_iy - start_iy) * _GRID_RES)}

    while open_set:
        _, current = heapq.heappop(open_set)
        if current == goal:
            # reconstruct path
            path = []
            while current != start:
                path.append(_world_from_grid(*current))
                current = came_from[current]
            path.append(_world_from_grid(*start))
            path.reverse()
            return path

        cx, cy = current
        for nx_i, ny_i in _neighbors(cx, cy):
            neighbor = (nx_i, ny_i)
            if neighbor not in free:
                continue
            # verify the straight segment between cells respects clearance
            p = _world_from_grid(cx, cy)
            q = _world_from_grid(nx_i, ny_i)
            if segment_clearance(p, q) < _MIN_CLEARANCE:
                continue
            tentative_g = g_score[current] + math.hypot((nx_i - cx) * _GRID_RES,
                                                       (ny_i - cy) * _GRID_RES)
            if tentative_g < g_score.get(neighbor, float('inf')):
                came_from[neighbor] = current
                g_score[neighbor] = tentative_g
                f = tentative_g + math.hypot((goal_ix - nx_i) * _GRID_RES,
                                            (goal_iy - ny_i) * _GRID_RES)
                f_score[neighbor] = f
                heapq.heappush(open_set, (f, neighbor))

    # No path found – fall back to direct line (will be filtered later)
    return [START[:2], GOAL[:2]]


def _prune_path(path):
    """Remove unnecessary collinear points (simple linear scan)."""
    if len(path) <= 2:
        return path
    pruned = [path[0]]
    for i in range(1, len(path) - 1):
        x0, y0 = pruned[-1]
        x1, y1 = path[i]
        x2, y2 = path[i + 1]
        # compute area of triangle; if near zero, middle point is collinear
        area = abs((x1 - x0) * (y2 - y0) - (x2 - x0) * (y1 - y0))
        if area > 1e-3:
            pruned.append((x1, y1))
    pruned.append(path[-1])
    return pruned


def _init_path():
    """Compute and store the global path way‑points."""
    global _PATH_WAYPOINTS, _CURRENT_IDX, _PATH_COMPUTED
    raw_path = _astar(START[:2], GOAL[:2])
    _PATH_WAYPOINTS = _prune_path(raw_path)
    _CURRENT_IDX = 1  # first target is the second point (index 0 is START)
    _PATH_COMPUTED = True
    # DBG: basic statistics about the computed path
    seg_lengths = [math.hypot(_PATH_WAYPOINTS[i][0] - _PATH_WAYPOINTS[i - 1][0],
                              _PATH_WAYPOINTS[i][1] - _PATH_WAYPOINTS[i - 1][1])
                   for i in range(1, len(_PATH_WAYPOINTS))]
    total_len = sum(seg_lengths)
    min_clear = min(segment_clearance(_PATH_WAYPOINTS[i - 1], _PATH_WAYPOINTS[i])
                    for i in range(1, len(_PATH_WAYPOINTS))) if len(_PATH_WAYPOINTS) > 1 else 0.0
    print(f"DBG path points={len(_PATH_WAYPOINTS)} total_len={total_len:.2f} min_clear={min_clear:.2f}")


def _next_target(pose):
    """Return the current waypoint (x, y) we are heading for."""
    global _CURRENT_IDX, _PATH_WAYPOINTS
    # Advance index if we are close enough to the current target
    while _CURRENT_IDX < len(_PATH_WAYPOINTS):
        tx, ty = _PATH_WAYPOINTS[_CURRENT_IDX]
        dist = math.hypot(tx - pose[0], ty - pose[1])
        if dist < 0.35:
            _CURRENT_IDX += 1
        else:
            break
    # If we have passed the last waypoint, target is GOAL position
    if _CURRENT_IDX >= len(_PATH_WAYPOINTS):
        return GOAL[:2]
    return _PATH_WAYPOINTS[_CURRENT_IDX]


def controller(t, pose, env):
    """Main controller – computes a static path once, then follows it using
    choose_command(). All obstacle avoidance (static & dynamic) is delegated
    to choose_command() via its safety checks."""
    global _PATH_COMPUTED

    # Record current pose for the tracking subsystem (unchanged from base)
    _BASE_DBG_STATE["t"] = t
    _BASE_POSES.append((t, pose[0], pose[1], pose[2]))
    while _BASE_POSES and t - _BASE_POSES[0][0] > 1.0:
        _BASE_POSES.pop(0)

    # Update moving‑object tracking (base code)
    try:
        _base_track_step(t)
    except Exception as e:  # pragma: no cover
        if _BASE_OBJ_ST["error"] is None:
            _BASE_OBJ_ST["error"] = repr(e)
            print("DBG [base] observed_objects() 갱신 오류:", repr(e))

    # Compute static path once
    if not _PATH_COMPUTED:
        _init_path()

    # Determine the current waypoint we should head for
    target_xy = _next_target(pose)

    # ----- Follow‑the‑waypoint logic (same as the documented “추종 방법”) -----
    tx, ty = target_xy
    x, y, yaw = pose
    dist = math.hypot(tx - x, ty - y)
    e = math.atan2(ty - y, tx - x) - yaw
    e = math.atan2(math.sin(e), math.cos(e))   # wrap to [-π, π]

    # Goal alignment & termination handling
    if _CURRENT_IDX >= len(_PATH_WAYPOINTS):
        # At final GOAL – rotate to goal yaw and stop when aligned
        goal_yaw = GOAL[2]
        e_goal = math.atan2(math.sin(goal_yaw - yaw), math.cos(goal_yaw - yaw))
        if abs(e_goal) < 0.05:
            # ask choose_command to confirm stop
            v_cmd, w_cmd, info = choose_command(0.0, 0.0, GOAL[:2])
            done = (v_cmd == 0.0 and w_cmd == 0.0)
            return v_cmd, w_cmd, done
        # rotate in place toward goal yaw
        v_follow = 0.0
        w_follow = max(-0.4, min(0.4, 1.5 * e_goal))
        v_cmd, w_cmd, info = choose_command(v_follow, w_follow, GOAL[:2])
        return v_cmd, w_cmd, False

    # Normal waypoint tracking
    if abs(e) > 0.35:
        v_follow = 0.0
        w_follow = max(-0.4, min(0.4, 1.5 * e))
    else:
        v_follow = min(0.3, 0.5 * dist + 0.1)
        w_follow = max(-0.4, min(0.4, 1.5 * e))

    # Let choose_command decide the safe command (including possible stop/wait)
    v_cmd, w_cmd, info = choose_command(v_follow, w_follow, target_xy)

    # Not finished yet
    return v_cmd, w_cmd, False


# ========================= [END EDIT REGION] ===============================
```