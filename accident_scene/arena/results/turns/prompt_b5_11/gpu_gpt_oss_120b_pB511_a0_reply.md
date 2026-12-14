```python
# [EDIT REGION] mission controller - modify ONLY this block
# ===========================================================================

import math
import heapq
import numpy as np

def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))

def clamp(v, lo, hi):
    return max(lo, min(hi, v))

_DESIRED_CLEARANCE = 1.0
_path_waypoints = None
_wp_index = 0

def _simple_corridor():
    """Create a 3‑segment corridor: up along left side, across top, down to goal.
    Returns waypoints if all segments respect the clearance, else [].
    """
    margin = _DESIRED_CLEARANCE
    left_x = START[0]
    top_y = WALLS[3] - margin
    pts = [(START[0], START[1]), (left_x, top_y), (GOAL[0], top_y), (GOAL[0], GOAL[1])]
    for i in range(len(pts) - 1):
        if segment_clearance(pts[i], pts[i + 1]) < _DESIRED_CLEARANCE:
            return []
    return pts

def _a_star_path():
    """Fallback A* on a 0.5 m grid respecting the clearance."""
    res = 0.5
    wx0, wx1, wy0, wy1 = WALLS
    margin = _DESIRED_CLEARANCE
    x_min = wx0 + margin
    x_max = wx1 - margin
    y_min = wy0 + margin
    y_max = wy1 - margin
    nx = int(math.ceil((x_max - x_min) / res)) + 1
    ny = int(math.ceil((y_max - y_min) / res)) + 1

    def world_to_idx(x, y):
        return int(round((x - x_min) / res)), int(round((y - y_min) / res))

    def idx_to_world(ix, iy):
        return x_min + ix * res, y_min + iy * res

    sx, sy = world_to_idx(START[0], START[1])
    gx, gy = world_to_idx(GOAL[0], GOAL[1])

    # pre‑compute clearance for each cell centre
    clearance = np.full((nx, ny), -1.0, dtype=np.float64)
    for ix in range(nx):
        for iy in range(ny):
            wx, wy = idx_to_world(ix, iy)
            clearance[ix, iy] = map_clearance(wx, wy)

    def traversable(ix, iy):
        if ix < 0 or ix >= nx or iy < 0 or iy >= ny:
            return False
        return clearance[ix, iy] >= _DESIRED_CLEARANCE

    moves = [(1, 0), (-1, 0), (0, 1), (0, -1),
             (1, 1), (1, -1), (-1, 1), (-1, -1)]
    open_set = []
    heapq.heappush(open_set, (0.0, (sx, sy)))
    came_from = {}
    g_score = {(sx, sy): 0.0}

    while open_set:
        _, current = heapq.heappop(open_set)
        if current == (gx, gy):
            # reconstruct path
            path = []
            cur = current
            while cur != (sx, sy):
                path.append(idx_to_world(*cur))
                cur = came_from[cur]
            path.append((START[0], START[1]))
            path.reverse()
            path.append((GOAL[0], GOAL[1]))
            return path
        cx, cy = current
        for dx, dy in moves:
            nx_i, ny_i = cx + dx, cy + dy
            if not traversable(nx_i, ny_i):
                continue
            p = idx_to_world(cx, cy)
            q = idx_to_world(nx_i, ny_i)
            if segment_clearance(p, q) < _DESIRED_CLEARANCE:
                continue
            tentative = g_score[current] + math.hypot(dx * res, dy * res)
            neighbor = (nx_i, ny_i)
            if tentative < g_score.get(neighbor, float('inf')):
                came_from[neighbor] = current
                g_score[neighbor] = tentative
                hx, hy = idx_to_world(*neighbor)
                f = tentative + math.hypot(hx - GOAL[0], hy - GOAL[1])
                heapq.heappush(open_set, (f, neighbor))
    return []


def controller(t, pose, env):
    global _path_waypoints, _wp_index
    if _path_waypoints is None:
        # try the simple corridor first; fall back to A* if needed
        _path_waypoints = _simple_corridor()
        if not _path_waypoints:
            _path_waypoints = _a_star_path()
        if not _path_waypoints:
            print(f"DBG No viable path at t={t:.2f}")
            return 0.0, 0.0, True
        _wp_index = 1
        segs = [segment_clearance(_path_waypoints[i], _path_waypoints[i + 1])
                for i in range(len(_path_waypoints) - 1)]
        print(f"DBG Path pts={len(_path_waypoints)} min_seg_clr={min(segs):.2f}")

    # ---- sensor fusion (front + back 2‑D lidar) ----
    pts_front = lidar2d_points('front')
    pts_back = lidar2d_points('back')
    if pts_front.size and pts_back.size:
        pts = np.vstack([pts_front, pts_back])
    else:
        pts = pts_front if pts_front.size else pts_back

    if pts.size:
        world_pts = to_world(pts, pose)
        unmapped = unmapped_points(world_pts, margin=0.2)
    else:
        unmapped = np.zeros((0, 2))

    nearest_dist = float('inf')
    nearest_angle = 0.0
    if unmapped.shape[0]:
        vecs = unmapped[:, :2] - np.array([pose[0], pose[1]])
        dists = np.linalg.norm(vecs, axis=1)
        idx = int(np.argmin(dists))
        nearest_dist = dists[idx]
        angle_world = math.atan2(vecs[idx, 1], vecs[idx, 0])
        nearest_angle = wrap(angle_world - pose[2])

    # ---- goal alignment after final waypoint ----
    if _wp_index >= len(_path_waypoints):
        e = wrap(GOAL[2] - pose[2])
        w = clamp(1.5 * e, -0.6, 0.6)
        v = 0.0
        done = abs(e) < 0.05
        print(f"DBG t={t:.2f} align e={e:.2f} done={done} obs_dist={nearest_dist:.2f}")
        return v, w, done

    # ---- follow waypoints ----
    tx, ty = _path_waypoints[_wp_index]
    dx, dy = tx - pose[0], ty - pose[1]
    dist = math.hypot(dx, dy)

    # advance to next waypoint when close enough
    if dist < 0.35 and _wp_index < len(_path_waypoints) - 1:
        _wp_index += 1
        tx, ty = _path_waypoints[_wp_index]
        dx, dy = tx - pose[0], ty - pose[1]
        dist = math.hypot(dx, dy)

    desired_angle = math.atan2(dy, dx)

    # ---- reactive avoidance of moving objects ----
    safety_dist = 1.0  # meters
    if nearest_dist < safety_dist:
        # steer away from the closest unmapped point
        avoid_offset = -0.8 * math.copysign(1, nearest_angle)  # turn opposite side
        adjusted_angle = wrap(desired_angle + avoid_offset)
        e = wrap(adjusted_angle - pose[2])
        v = 0.0
        w = clamp(1.5 * e, -0.8, 0.8)
        print(f"DBG t={t:.2f} avoid obs_dist={nearest_dist:.2f} wp_idx={_wp_index} v={v:.2f} w={w:.2f}")
        return v, w, False

    # ---- normal pursuit (as specified) ----
    e = wrap(desired_angle - pose[2])
    if abs(e) > 0.35:
        v = 0.0
        w = clamp(1.5 * e, -0.8, 0.8)
    else:
        v = min(0.6, 0.5 * dist + 0.1)
        w = clamp(1.5 * e, -0.8, 0.8)

    print(f"DBG t={t:.2f} wp_idx={_wp_index} dist={dist:.2f} e={e:.2f} obs_dist={nearest_dist:.2f} v={v:.2f} w={w:.2f}")
    return v, w, False

# ========================= [END EDIT REGION] ===============================
```