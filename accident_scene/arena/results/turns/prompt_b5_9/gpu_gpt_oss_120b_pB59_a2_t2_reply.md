```python
# [EDIT REGION] mission controller - modify ONLY this block
import math, heapq
from collections import deque

# Global state
_path = None          # list of (x, y) waypoints
_wp_idx = 0           # current waypoint index

def wrap_angle(a):
    return math.atan2(math.sin(a), math.cos(a))

def compute_path(start, goal, safety=1.5, res=0.2):
    """A* on a regular grid respecting a clearance `safety` from all static map objects."""
    wx0, wx1, wy0, wy1 = WALLS
    margin = safety
    x0 = wx0 + margin
    x1 = wx1 - margin
    y0 = wy0 + margin
    y1 = wy1 - margin
    nx = int((x1 - x0) / res) + 1
    ny = int((y1 - y0) / res) + 1

    def idx_to_world(ix, iy):
        return (x0 + ix * res, y0 + iy * res)

    sx = int((start[0] - x0) / res)
    sy = int((start[1] - y0) / res)
    gx = int((goal[0] - x0) / res)
    gy = int((goal[1] - y0) / res)
    sx = max(0, min(nx - 1, sx)); sy = max(0, min(ny - 1, sy))
    gx = max(0, min(nx - 1, gx)); gy = max(0, min(ny - 1, gy))

    start_idx = (sx, sy)
    goal_idx = (gx, gy)

    open_set = []
    heapq.heappush(open_set, (0.0, start_idx))
    came_from = {}
    g_score = {start_idx: 0.0}

    def heuristic(ix, iy):
        wx, wy = idx_to_world(ix, iy)
        return math.hypot(wx - goal[0], wy - goal[1])

    while open_set:
        _, current = heapq.heappop(open_set)
        if current == goal_idx:
            # reconstruct path
            path = []
            cur = current
            while cur != start_idx:
                path.append(idx_to_world(*cur))
                cur = came_from[cur]
            path.append(start)
            path.reverse()
            return path

        cx, cy = current
        for dx in (-1, 0, 1):
            for dy in (-1, 0, 1):
                if dx == 0 and dy == 0:
                    continue
                nx_i = cx + dx
                ny_i = cy + dy
                if not (0 <= nx_i < nx and 0 <= ny_i < ny):
                    continue
                p1 = idx_to_world(cx, cy)
                p2 = idx_to_world(nx_i, ny_i)
                if segment_clearance(p1, p2) < safety:
                    continue
                tentative_g = g_score[current] + math.hypot(p2[0] - p1[0], p2[1] - p1[1])
                neighbor = (nx_i, ny_i)
                if tentative_g < g_score.get(neighbor, 1e9):
                    came_from[neighbor] = current
                    g_score[neighbor] = tentative_g
                    f = tentative_g + heuristic(nx_i, ny_i)
                    heapq.heappush(open_set, (f, neighbor))
    return None

def controller(t, pose, env):
    global _path, _wp_idx
    x, y, yaw = pose

    # -----------------------------------------------------------------
    # Initialise static path (once)
    # -----------------------------------------------------------------
    if _path is None:
        _path = compute_path((START[0], START[1]), (GOAL[0], GOAL[1]), safety=1.5, res=0.2)
        if _path is None:
            print("DBG", "[0] Path planning failed")
            return 0.0, 0.0, False
        _wp_idx = 1          # first waypoint after start
        print("DBG", f"[0] Planned {len(_path)} waypoints with safety 1.5")

    # -----------------------------------------------------------------
    # Dynamic obstacle detection – use ONLY the two 2‑D lidars
    # -----------------------------------------------------------------
    front = lidar2d_points("front")
    back  = lidar2d_points("back")
    if front.size and back.size:
        pts2d = np.vstack((front, back))
    elif front.size:
        pts2d = front
    elif back.size:
        pts2d = back
    else:
        pts2d = np.zeros((0, 2))

    moving_pts = np.zeros((0, 2))
    if pts2d.shape[0]:
        world_pts = to_world(pts2d, pose)
        # keep points that are not part of the static map
        moving_pts = unmapped_points(world_pts, margin=0.05)

    # -----------------------------------------------------------------
    # Simple stop‑and‑wait if a moving obstacle is detected ahead
    # -----------------------------------------------------------------
    danger_radius = 1.2            # meters
    obstacle_ahead = False
    if moving_pts.shape[0]:
        vecs = moving_pts - np.array([x, y])
        dists = np.hypot(vecs[:, 0], vecs[:, 1])
        angles = np.arctan2(vecs[:, 1], vecs[:, 0]) - yaw
        angles = np.arctan2(np.sin(angles), np.cos(angles))
        front_mask = np.abs(angles) < (math.pi / 2)   # 180° front cone
        if np.any(front_mask & (dists < danger_radius)):
            obstacle_ahead = True
            min_dist = dists[front_mask & (dists < danger_radius)].min()
    if obstacle_ahead:
        print("DBG", f"[t{t:.2f}] stop for obstacle dist:{min_dist:.2f}")
        return 0.0, 0.0, False

    # -----------------------------------------------------------------
    # Normal path‑following (the verified controller law)
    # -----------------------------------------------------------------
    if _wp_idx >= len(_path):
        # final alignment to goal yaw
        e = wrap_angle(GOAL[2] - yaw)
        if abs(e) < 0.05:
            print("DBG", f"[t{t:.2f}] goal aligned, done")
            return 0.0, 0.0, True
        w = max(-0.6, min(0.6, 1.5 * e))
        print("DBG", f"[t{t:.2f}] aligning e:{e:.2f} w:{w:.2f}")
        return 0.0, w, False

    tx, ty = _path[_wp_idx]
    dx, dy = tx - x, ty - y
    dist = math.hypot(dx, dy)
    e = wrap_angle(math.atan2(dy, dx) - yaw)

    # advance waypoint if close enough (except final)
    if dist < 0.35 and _wp_idx < len(_path) - 1:
        _wp_idx += 1
        tx, ty = _path[_wp_idx]
        dx, dy = tx - x, ty - y
        dist = math.hypot(dx, dy)
        e = wrap_angle(math.atan2(dy, dx) - yaw)

    if abs(e) > 0.35:
        v = 0.0
        w = max(-0.8, min(0.8, 1.5 * e))
    else:
        v = min(0.6, 0.5 * dist + 0.1)
        w = max(-0.8, min(0.8, 1.5 * e))

    print("DBG", f"[t{t:.2f}] wp:{_wp_idx}/{len(_path)-1} d:{dist:.2f} e:{e:.2f} v:{v:.2f} w:{w:.2f}")
    return v, w, False
# ========================= [END EDIT REGION] ===============================
```