```python
# [EDIT REGION] mission controller - modify ONLY this block
# ===========================================================================

import numpy as np

# Global state
_PATH = None          # list of (x, y) waypoints from START to GOAL
_WP_IDX = 0           # current waypoint index
_WAIT_COUNT = 0       # consecutive stop steps due to dynamic block
_WAIT_THRESHOLD = 300  # steps (~5 s) before giving up waiting
_SAFE_RADIUS = 1.2    # safety distance from any map obstacle (m)
_RES = 0.25           # grid resolution for A* (m)
_HORIZON = 5.0        # seconds to look ahead for moving objects
_DT_PRED = 0.2        # prediction step (s)
_MAX_PATH_CHECK_DIST = 12.0  # how far ahead on the path to consider for dynamic blocks (m)
_BLOCK_DIST_THRESH = 2.0     # only consider objects within this distance to the path (m)


def _grid_coords(x, y):
    wx0, _, wy0, _ = WALLS
    return int((x - wx0) / _RES), int((y - wy0) / _RES)


def _world_from_idx(ix, iy):
    wx0, _, wy0, _ = WALLS
    return wx0 + ix * _RES + _RES / 2.0, wy0 + iy * _RES + _RES / 2.0


def _neighbors(ix, iy):
    for dx, dy in ((1, 0), (-1, 0), (0, 1), (0, -1), (1, 1), (1, -1), (-1, 1), (-1, -1)):
        yield ix + dx, iy + dy


def _heuristic(a, b):
    return math.hypot(a[0] - b[0], a[1] - b[1])


def _plan_path():
    start = START[:2]
    goal = GOAL[:2]
    sx, sy = _grid_coords(*start)
    gx, gy = _grid_coords(*goal)
    open_set = []
    heapq.heappush(open_set, (0 + _heuristic(start, goal), 0, (sx, sy)))
    came = {}
    g_score = {(sx, sy): 0}
    while open_set:
        _, g, (ix, iy) = heapq.heappop(open_set)
        if (ix, iy) == (gx, gy):
            path = []
            cur = (ix, iy)
            while cur != (sx, sy):
                path.append(_world_from_idx(*cur))
                cur = came[cur]
            path.append(start)
            path.reverse()
            path.append(goal)
            return path
        for nx, ny in _neighbors(ix, iy):
            wx, wy = _world_from_idx(nx, ny)
            if not (WALLS[0] + _SAFE_RADIUS <= wx <= WALLS[1] - _SAFE_RADIUS and
                    WALLS[2] + _SAFE_RADIUS <= wy <= WALLS[3] - _SAFE_RADIUS):
                continue
            if map_clearance(wx, wy) < _SAFE_RADIUS:
                continue
            tentative_g = g + _heuristic((ix, iy), (nx, ny)) * _RES
            if (nx, ny) not in g_score or tentative_g < g_score[(nx, ny)]:
                g_score[(nx, ny)] = tentative_g
                f = tentative_g + _heuristic((wx, wy), goal)
                heapq.heappush(open_set, (f, tentative_g, (nx, ny)))
                came[(nx, ny)] = (ix, iy)
    return None


def _point_to_segment_dist(px, py, ax, ay, bx, by):
    vx, vy = bx - ax, by - ay
    wx, wy = px - ax, py - ay
    c1 = vx * wx + vy * wy
    if c1 <= 0:
        return math.hypot(px - ax, py - ay)
    c2 = vx * vx + vy * vy
    if c2 <= c1:
        return math.hypot(px - bx, py - by)
    b = c1 / c2
    pbx, pby = ax + b * vx, ay + b * vy
    return math.hypot(px - pbx, py - pby)


def _path_segments_ahead(pose, path, idx, max_dist=_MAX_PATH_CHECK_DIST):
    x, y, _ = pose
    remaining = max_dist
    ax, ay = x, y
    bx, by = path[idx]
    seg_len = math.hypot(bx - ax, by - ay)
    if seg_len > 0:
        if seg_len > remaining:
            ratio = remaining / seg_len
            yield ax, ay, ax + (bx - ax) * ratio, ay + (by - ay) * ratio
            return
        else:
            yield ax, ay, bx, by
            remaining -= seg_len
    for i in range(idx, len(path) - 1):
        ax, ay = path[i]
        bx, by = path[i + 1]
        seg_len = math.hypot(bx - ax, by - ay)
        if seg_len >= remaining:
            ratio = remaining / seg_len
            yield ax, ay, ax + (bx - ax) * ratio, ay + (by - ay) * ratio
            break
        else:
            yield ax, ay, bx, by
            remaining -= seg_len


def _moving_obstacle_blocks_path(pose, path, idx, objs):
    for o in objs:
        # quick check: is object currently near the considered path region?
        close = False
        for ax, ay, bx, by in _path_segments_ahead(pose, path, idx):
            if _point_to_segment_dist(o["x"], o["y"], ax, ay, bx, by) <= _BLOCK_DIST_THRESH:
                close = True
                break
        if not close:
            continue
        vx = o["vx"] if o["vel_ok"] else 0.0
        vy = o["vy"] if o["vel_ok"] else 0.0
        for dt in np.arange(0, _HORIZON + _DT_PRED, _DT_PRED):
            ox = o["x"] + vx * dt
            oy = o["y"] + vy * dt
            for ax, ay, bx, by in _path_segments_ahead(pose, path, idx):
                if _point_to_segment_dist(ox, oy, ax, ay, bx, by) < _SAFE_RADIUS + o["radius"]:
                    return True
    return False


def _segment_clear_of_map(pose, v, dt=1 / 60.0):
    if v == 0:
        return True
    x, y, yaw = pose
    nx = x + v * dt * math.cos(yaw)
    ny = y + v * dt * math.sin(yaw)
    return segment_clearance((x, y), (nx, ny)) >= _SAFE_RADIUS


def controller(t, pose, env):
    global _PATH, _WP_IDX, _WAIT_COUNT
    if _PATH is None:
        _PATH = _plan_path()
        if _PATH is None:
            print("DBG [plan] no path found")
            return 0.0, 0.0, False
        print(f"DBG [plan] path points={len(_PATH)} start={_PATH[0]} goal={_PATH[-1]}")
        _WP_IDX = 1
        _WAIT_COUNT = 0

    # Goal alignment phase
    if _WP_IDX >= len(_PATH):
        e = (GOAL[2] - pose[2] + math.pi) % (2 * math.pi) - math.pi
        w = max(-0.4, min(0.4, 1.5 * e))
        v = 0.0
        done = abs(e) < 0.05
        print(f"DBG [align] t={t:.2f} e={e:.3f} v={v:.2f} w={w:.2f} done={done}")
        return v, w, done

    tx, ty = _PATH[_WP_IDX]
    x, y, yaw = pose
    dx, dy = tx - x, ty - y
    dist = math.hypot(dx, dy)
    target_angle = math.atan2(dy, dx)
    e = (target_angle - yaw + math.pi) % (2 * math.pi) - math.pi

    if dist < 0.35:
        _WP_IDX += 1
        _WAIT_COUNT = 0
        return controller(t, pose, env)

    # Base tracking law (same as spec)
    if abs(e) > 0.35:
        v_cmd = 0.0
        w_cmd = max(-0.4, min(0.4, 1.5 * e))
    else:
        v_cmd = min(0.3, 0.5 * dist + 0.1)
        w_cmd = max(-0.4, min(0.4, 1.5 * e))

    objs = observed_objects()
    blocked = _moving_obstacle_blocks_path(pose, _PATH, _WP_IDX, objs)

    if blocked:
        if _WAIT_COUNT < _WAIT_THRESHOLD:
            v_cmd, w_cmd = 0.0, 0.0
            _WAIT_COUNT += 1
            print(f"DBG [stop] t={t:.2f} reason=dynamic_block cnt={len(objs)} wait={_WAIT_COUNT}")
        else:
            print(f"DBG [override] t={t:.2f} dynamic block ignored after wait={_WAIT_COUNT}")
            _WAIT_COUNT = 0
    else:
        _WAIT_COUNT = 0
        if not _segment_clear_of_map(pose, v_cmd):
            v_cmd = 0.0
            print(f"DBG [stop] t={t:.2f} reason=static_clearance")

    print(f"DBG [ctrl] t={t:.2f} wp={_WP_IDX}/{len(_PATH)-1} dist={dist:.2f} e={e:.2f} v={v_cmd:.2f} w={w_cmd:.2f} obs={len(objs)}")
    return v_cmd, w_cmd, False

# ========================= [END EDIT REGION] ===============================
```