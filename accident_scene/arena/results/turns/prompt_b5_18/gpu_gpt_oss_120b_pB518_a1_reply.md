```python
# [EDIT REGION] mission controller - modify ONLY this block
# ===========================================================================

import heapq
import math

# ----------------------------------------------------------------------
# Global state for the controller
# ----------------------------------------------------------------------
_PATH = None          # List of (x, y) waypoints from START to GOAL
_PATH_IDX = 0         # Index of the next waypoint to head for
_DETOUR = None        # Temporary lateral waypoint to avoid a moving object


def _grid_coords(x, y, res):
    """Convert world (x, y) to integer grid coordinates."""
    return int(round(x / res)), int(round(y / res))


def _world_from_grid(ix, iy, res):
    """Convert integer grid coordinates back to world (x, y)."""
    return ix * res, iy * res


def _neighbors(ix, iy):
    """8‑connected neighbor offsets."""
    for dx, dy in ((1, 0), (-1, 0), (0, 1), (0, -1),
                   (1, 1), (1, -1), (-1, 1), (-1, -1)):
        yield ix + dx, iy + dy


def _edge_clear(p, q, min_clear=0.5):
    """True if the straight segment p‑q stays at least `min_clear` m from any map object."""
    return segment_clearance(p, q) >= min_clear


def _plan_path(start_xy, goal_xy):
    """
    Simple A* on a uniform grid.  Cell size = 0.5 m.
    Edges are kept only if the whole segment respects the required clearance.
    The returned list includes start and goal.
    """
    res = 0.5
    sx, sy = _grid_coords(*start_xy, res)
    gx, gy = _grid_coords(*goal_xy, res)

    # bounds from WALLS, with a 0.5 m safety margin
    wx0, wx1, wy0, wy1 = WALLS
    min_ix, max_ix = _grid_coords(wx0 + 0.5, 0, res)[0], _grid_coords(wx1 - 0.5, 0, res)[0]
    min_iy, max_iy = _grid_coords(0, wy0 + 0.5, res)[1], _grid_coords(0, wy1 - 0.5, res)[1]

    open_set = [(0.0, (sx, sy))]
    came_from = {}
    g_score = {(sx, sy): 0.0}
    while open_set:
        _, (ix, iy) = heapq.heappop(open_set)
        if (ix, iy) == (gx, gy):
            # reconstruct
            path = []
            cur = (ix, iy)
            while cur != (sx, sy):
                path.append(_world_from_grid(*cur, res))
                cur = came_from[cur]
            path.append(start_xy)
            path.reverse()
            return path

        for nx, ny in _neighbors(ix, iy):
            if not (min_ix <= nx <= max_ix and min_iy <= ny <= max_iy):
                continue
            p = _world_from_grid(ix, iy, res)
            q = _world_from_grid(nx, ny, res)
            if not _edge_clear(p, q):
                continue
            tentative_g = g_score[(ix, iy)] + math.hypot(q[0] - p[0], q[1] - p[1])
            if (nx, ny) not in g_score or tentative_g < g_score[(nx, ny)]:
                g_score[(nx, ny)] = tentative_g
                f = tentative_g + math.hypot(goal_xy[0] - q[0], goal_xy[1] - q[1])
                heapq.heappush(open_set, (f, (nx, ny)))
                came_from[(nx, ny)] = (ix, iy)

    # No path found
    return None


def _smooth_path(raw):
    """Remove unnecessary intermediate points while keeping clearance."""
    if not raw or len(raw) <= 2:
        return raw
    smooth = [raw[0]]
    i = 0
    while i < len(raw) - 1:
        # try to jump as far as possible
        j = len(raw) - 1
        while j > i + 1:
            if _edge_clear(smooth[-1], raw[j]):
                break
            j -= 1
        smooth.append(raw[j])
        i = j
    return smooth


def _init_path():
    """Compute and store the global path (once)."""
    global _PATH, _PATH_IDX
    raw = _plan_path(START[:2], GOAL[:2])
    if raw is None:
        print("DBG [path] no grid path found, will fall back to straight line")
        _PATH = [START[:2], GOAL[:2]]
    else:
        _PATH = _smooth_path(raw)
    _PATH_IDX = 0
    # diagnostic output (first 5 points)
    dbg_pts = "; ".join(f"({x:.2f},{y:.2f})" for x, y in _PATH[:5])
    print(f"DBG [path] planned {len(_PATH)} pts: {dbg_pts}")


def _current_target():
    """Return the current waypoint we are heading for."""
    global _PATH_IDX, _PATH
    if _PATH_IDX >= len(_PATH):
        return GOAL[:2]
    return _PATH[_PATH_IDX]


def _advance_waypoint(x, y):
    """Advance index if we are close enough to the current waypoint."""
    global _PATH_IDX
    tx, ty = _current_target()
    if math.hypot(tx - x, ty - y) <= 0.35:   # pass radius
        _PATH_IDX += 1


def _detour_needed(x, y, yaw):
    """
    Examine moving objects and decide whether we must step aside.
    Returns a lateral offset point or None.
    """
    objs = observed_objects()
    if not objs:
        return None

    # direction to the current waypoint (or goal if path finished)
    tx, ty = _current_target()
    dir_vec = (tx - x, ty - y)
    dir_len = math.hypot(*dir_vec)
    if dir_len < 1e-3:
        return None
    dir_unit = (dir_vec[0] / dir_len, dir_vec[1] / dir_len)

    # perpendicular unit (left side)
    perp = (-dir_unit[1], dir_unit[0])

    for o in objs:
        # ignore objects that are far or not moving enough
        if o["speed"] < 0.1:
            continue
        # vector from robot to object
        ox, oy = o["x"], o["y"]
        rel = (ox - x, oy - y)
        # projection on forward direction
        fwd = rel[0] * dir_unit[0] + rel[1] * dir_unit[1]
        if fwd < -0.2:      # object behind us
            continue
        # lateral distance to the line
        lat = abs(rel[0] * perp[0] + rel[1] * perp[1])
        # if the object will intersect the line within a short horizon
        if fwd < 2.0 and lat < 0.5:
            # pick a side that is clear
            side_point = (x + perp[0] * 1.0, y + perp[1] * 1.0)
            if _edge_clear((x, y), side_point):
                return side_point
            # try the opposite side
            side_point = (x - perp[0] * 1.0, y - perp[1] * 1.0)
            if _edge_clear((x, y), side_point):
                return side_point
    return None


def controller(t, pose, env):
    """Main controller – plans a path once, then follows it while avoiding moving objects."""
    global _PATH, _PATH_IDX, _DETOUR

    # keep the global pose history for tracking (handled by the harness wrapper)
    # ----------------------------------------------------------------------
    # Initialise the path on the first call
    if _PATH is None:
        _init_path()

    x, y, yaw = pose

    # ----------------------------------------------------------------------
    # Detour handling – if we are waiting for a moving object, stay off the line
    if _DETOUR is not None:
        # we have an active lateral waypoint; head for it
        target_xy = _DETOUR
        # check if we have arrived at the detour point
        if math.hypot(target_xy[0] - x, target_xy[1] - y) <= 0.35:
            _DETOUR = None      # finished detour, resume normal path
        # fall through to command generation
    else:
        # maybe we need to create a detour because a moving object will cross our line
        det = _detour_needed(x, y, yaw)
        if det is not None:
            _DETOUR = det
            target_xy = _DETOUR
        else:
            # normal path following
            _advance_waypoint(x, y)
            target_xy = _current_target()

    # ----------------------------------------------------------------------
    # Goal alignment logic (as described in the prompt)
    d_goal = math.hypot(GOAL[0] - x, GOAL[1] - y)
    e_yaw = math.atan2(math.sin(GOAL[2] - yaw), math.cos(GOAL[2] - yaw))

    if d_goal <= 0.5:
        # close enough to goal – first align yaw, then stop
        if abs(e_yaw) > 0.15:
            v_cmd, w_cmd, _ = choose_command(0.0,
                                             max(-0.4, min(0.4, 1.5 * e_yaw)),
                                             GOAL[:2])
            return v_cmd, w_cmd, False
        # aligned – ask for a full stop
        v_cmd, w_cmd, info = choose_command(0.0, 0.0, GOAL[:2])
        # only finish when the chooser really returns zero velocity
        done = (v_cmd == 0.0 and w_cmd == 0.0)
        return v_cmd, w_cmd, done

    # ----------------------------------------------------------------------
    # Follow the (possibly detour) waypoint
    tx, ty = target_xy
    dist = math.hypot(tx - x, ty - y)
    e = math.atan2(ty - y, tx - x) - yaw
    e = math.atan2(math.sin(e), math.cos(e))

    if abs(e) > 0.35:
        v_follow = 0.0
        w_follow = max(-0.4, min(0.4, 1.5 * e))
    else:
        v_follow = min(0.3, 0.5 * dist + 0.1)
        w_follow = max(-0.4, min(0.4, 1.5 * e))

    # feed the candidate to the safety‑aware chooser
    v_cmd, w_cmd, _ = choose_command(v_follow, w_follow, target_xy)

    return v_cmd, w_cmd, False

# ========================= [END EDIT REGION] ===============================
```