```python
# [EDIT REGION] mission controller - modify ONLY this block
# ===========================================================================

import math, heapq, numpy as np

_path = None          # static waypoints (x, y)
_next_wp = 0           # index of next waypoint
_min_clearance = 0.8   # clearance from static map (m)

# parameters for dynamic‑obstacle handling
_avoid_dist = 1.0      # start avoidance when a dynamic point is this close (m)
_avoid_wait = 0.5      # seconds to stay still after an avoidance turn
_avoid_until = 0.0     # simulation time until which we stay still
_dynamic_margin = 0.05 # margin for unmapped_points (points farther than this from any static object)

def _plan_path():
    """A* on a 0.2 m grid, returns a list of (x, y) from START to GOAL."""
    res = 0.2
    wx0, wx1, wy0, wy1 = WALLS
    xs = np.arange(wx0 + res/2, wx1, res)
    ys = np.arange(wy0 + res/2, wy1, res)

    def idx_to_world(ix, iy):
        return xs[ix], ys[iy]

    def world_to_idx(x, y):
        ix = int((x - (wx0 + res/2)) // res)
        iy = int((y - (wy0 + res/2)) // res)
        return ix, iy

    def free(x, y):
        return map_clearance(x, y) >= _min_clearance

    sx, sy = START[0], START[1]
    gx, gy = GOAL[0], GOAL[1]
    s_ix, s_iy = world_to_idx(sx, sy)
    g_ix, g_iy = world_to_idx(gx, gy)

    open_set = []
    heapq.heappush(open_set, (0.0, (s_ix, s_iy)))
    came_from = {}
    g_score = {(s_ix, s_iy): 0.0}

    def heuristic(ix, iy):
        wx, wy = idx_to_world(ix, iy)
        return math.hypot(wx - gx, wy - gy)

    while open_set:
        _, (cx, cy) = heapq.heappop(open_set)
        if (cx, cy) == (g_ix, g_iy):
            # reconstruct path
            path = []
            cur = (cx, cy)
            while cur != (s_ix, s_iy):
                path.append(idx_to_world(*cur))
                cur = came_from[cur]
            path.append((sx, sy))
            path.reverse()
            path.append((gx, gy))
            return path

        for dx in (-1, 0, 1):
            for dy in (-1, 0, 1):
                if dx == 0 and dy == 0:
                    continue
                nx, ny = cx + dx, cy + dy
                if not (0 <= nx < len(xs) and 0 <= ny < len(ys)):
                    continue
                wx, wy = idx_to_world(nx, ny)
                if not free(wx, wy):
                    continue
                tentative = g_score[(cx, cy)] + math.hypot(dx*res, dy*res)
                if (nx, ny) not in g_score or tentative < g_score[(nx, ny)]:
                    came_from[(nx, ny)] = (cx, cy)
                    g_score[(nx, ny)] = tentative
                    f = tentative + heuristic(nx, ny)
                    heapq.heappush(open_set, (f, (nx, ny)))
    return None

def _init_path():
    global _path, _next_wp
    _path = _plan_path()
    _next_wp = 1
    if _path is None:
        print("DBG", "[init] path planning failed")
    else:
        segs = [segment_clearance(_path[i], _path[i+1]) for i in range(len(_path)-1)]
        total = sum(math.hypot(_path[i+1][0]-_path[i][0],
                               _path[i+1][1]-_path[i][1]) for i in range(len(_path)-1))
        print("DBG", f"[init] pts={len(_path)} len={total:.2f} min_seg_clear={min(segs):.2f}")

def _dynamic_info(pose):
    """Return (dist, angle) of the nearest unmapped point, or (None, None)."""
    # combine front and back 2‑D lidar scans
    pts = np.vstack((lidar2d_points("front"), lidar2d_points("back")))
    if pts.shape[0] == 0:
        return None, None

    # convert to world coordinates and keep only points that are not close to any static map object
    world_pts = to_world(pts, pose)
    dyn_world = unmapped_points(world_pts, margin=_dynamic_margin)
    if dyn_world.shape[0] == 0:
        return None, None

    # transform back to robot frame to obtain distance and bearing
    x, y, yaw = pose
    c, s = math.cos(-yaw), math.sin(-yaw)
    rel = np.empty((dyn_world.shape[0], 2))
    rel[:,0] = c * (dyn_world[:,0] - x) - s * (dyn_world[:,1] - y)
    rel[:,1] = s * (dyn_world[:,0] - x) + c * (dyn_world[:,1] - y)

    dists = np.linalg.norm(rel, axis=1)
    idx = np.argmin(dists)
    angle = math.atan2(rel[idx,1], rel[idx,0])
    return dists[idx], angle

def controller(t, pose, env):
    global _path, _next_wp, _avoid_until

    # initialise static path on first call
    if _path is None:
        _init_path()
        if _path is None:
            return 0.0, 0.0, True

    # stay still for a short avoidance pause
    if t < _avoid_until:
        print(f"DBG t={t:.2f} waiting (until {_avoid_until:.2f})")
        return 0.0, 0.0, False

    # sense dynamic (moving) objects
    dyn_dist, dyn_angle = _dynamic_info(pose)
    if dyn_dist is not None and dyn_dist < _avoid_dist:
        # turn away from the closest dynamic point and pause briefly
        turn = -0.8 if dyn_angle > 0 else 0.8
        _avoid_until = t + _avoid_wait
        print(f"DBG t={t:.2f} dyn_dist={dyn_dist:.2f} angle={dyn_angle:.2f} avoid turn={turn:.2f}")
        return 0.0, turn, False

    # ----- waypoint following (verified method) -----
    x, y, yaw = pose
    if _next_wp >= len(_path):
        # final alignment at GOAL
        e = (GOAL[2] - yaw + math.pi) % (2*math.pi) - math.pi
        w = max(-0.6, min(0.6, 1.5 * e))
        done = abs(e) < 0.05
        print(f"DBG t={t:.2f} aligning e={e:.2f} w={w:.2f} done={done}")
        return 0.0, w, done

    tx, ty = _path[_next_wp]
    dx, dy = tx - x, ty - y
    dist = math.hypot(dx, dy)
    target_angle = math.atan2(dy, dx)
    e = (target_angle - yaw + math.pi) % (2*math.pi) - math.pi

    # advance to next waypoint if close enough
    if _next_wp < len(_path)-1 and dist < 0.35:
        _next_wp += 1
        print(f"DBG t={t:.2f} wp={_next_wp} reached dist={dist:.2f}")
        return 0.0, 0.0, False

    # control law (same as the verified method)
    if abs(e) > 0.35:
        v = 0.0
        w = max(-0.8, min(0.8, 1.5 * e))
    else:
        v = min(0.6, 0.5 * dist + 0.1)
        w = max(-0.8, min(0.8, 1.5 * e))

    print(f"DBG t={t:.2f} wp={_next_wp} dist={dist:.2f} e={e:.2f} v={v:.2f} w={w:.2f}")
    return v, w, False

# ========================= [END EDIT REGION] ===============================
```