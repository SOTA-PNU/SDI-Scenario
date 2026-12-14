```python
# [EDIT REGION] mission controller - modify ONLY this block
import math, heapq
from collections import deque

# Global state
_path = None          # list of (x, y) waypoints
_wp_idx = 0           # current waypoint index
_avoid = False        # whether we are currently avoiding a dynamic obstacle
_avoid_clear_timer = 0.0
_avoid_duration = 0.0

def wrap_angle(a):
    return math.atan2(math.sin(a), math.cos(a))

def compute_path(start, goal, safety=0.8, res=0.3):
    """A* on a uniform grid. Returns list of (x, y) waypoints including start and goal."""
    wx0, wx1, wy0, wy1 = WALLS
    margin = safety
    x0, x1 = wx0 + margin, wx1 - margin
    y0, y1 = wy0 + margin, wy1 - margin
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
            path.append((start[0], start[1]))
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
                tentative = g_score[current] + math.hypot(p2[0] - p1[0], p2[1] - p1[1])
                neighbor = (nx_i, ny_i)
                if tentative < g_score.get(neighbor, 1e9):
                    came_from[neighbor] = current
                    g_score[neighbor] = tentative
                    f = tentative + heuristic(nx_i, ny_i)
                    heapq.heappush(open_set, (f, neighbor))
    return None

def _detect_dynamic(pose, danger=0.8):
    """Return (has_obstacle, nearest_point, distance, angle_from_robot)."""
    front = lidar2d_points("front")
    back = lidar2d_points("back")
    pts = np.vstack((front, back)) if front.size and back.size else (
        front if front.size else (back if back.size else np.zeros((0, 2)))
    )
    cloud = lidar3d_points()
    if cloud.shape[0]:
        mask_z = (cloud[:, 2] > 0.2) & (cloud[:, 2] < 2.0)
        cloud = cloud[mask_z]
        if cloud.shape[0]:
            pts = np.vstack((pts, cloud[:, :2])) if pts.shape[0] else cloud[:, :2]
    if pts.shape[0] == 0:
        return False, None, None, None
    world_pts = to_world(pts, pose)
    x, y, _ = pose
    dists = np.hypot(world_pts[:, 0] - x, world_pts[:, 1] - y)
    mask = dists < danger
    if not np.any(mask):
        return False, None, None, None
    moving = world_pts[mask]
    dists = dists[mask]
    idx = dists.argmin()
    nearest = moving[idx]
    dist = dists[idx]
    angle = math.atan2(nearest[1] - y, nearest[0] - x)
    return True, nearest, dist, angle

def controller(t, pose, env):
    global _path, _wp_idx, _avoid, _avoid_clear_timer, _avoid_duration
    x, y, yaw = pose

    # Initial wait to let any mover near the start clear out
    if t < 5.0:
        print("DBG", f"[t{t:.2f}] waiting start delay")
        return 0.0, 0.0, False

    # Initialise path on first call
    if _path is None:
        _path = compute_path((START[0], START[1]), (GOAL[0], GOAL[1]), safety=0.8, res=0.3)
        if not _path:
            print("DBG", "[0] No path")
            return 0.0, 0.0, False
        _wp_idx = 1
        print("DBG", f"[0] Path points {_path.__len__()}")

    # Detect dynamic obstacles
    has_dyn, nearest, dist_dyn, angle_dyn = _detect_dynamic(pose, danger=0.8)
    danger = 0.8
    clear_thresh = 1.2

    if has_dyn and dist_dyn < danger:
        _avoid = True
        _avoid_clear_timer = 0.0
        _avoid_duration = 0.0
        print("DBG", f"[t{t:.2f}] avoid trigger d:{dist_dyn:.2f}")

    if _avoid:
        _avoid_duration += 1/60.0
        if not has_dyn or dist_dyn > clear_thresh:
            _avoid_clear_timer += 1/60.0
        else:
            _avoid_clear_timer = 0.0
        if _avoid_duration > 12.0:
            _avoid = False
            print("DBG", f"[t{t:.2f}] avoid forced clear after {_avoid_duration:.1f}s")
        elif _avoid_clear_timer >= 0.5:
            _avoid = False
            # Replan from current pose to goal after obstacle cleared
            _path = compute_path((x, y), (GOAL[0], GOAL[1]), safety=0.8, res=0.3)
            _wp_idx = 1 if _path else 0
            print("DBG", f"[t{t:.2f}] avoid cleared and replanned")
        else:
            print("DBG", f"[t{t:.2f}] avoiding stop")
            return 0.0, 0.0, False

    # Normal path following
    if _wp_idx >= len(_path):
        # Align to final yaw
        e = wrap_angle(GOAL[2] - yaw)
        if abs(e) < 0.05:
            print("DBG", f"[t{t:.2f}] goal done")
            return 0.0, 0.0, True
        w = max(-0.6, min(0.6, 1.5 * e))
        print("DBG", f"[t{t:.2f}] aligning e:{e:.2f} w:{w:.2f}")
        return 0.0, w, False

    tx, ty = _path[_wp_idx]
    dx, dy = tx - x, ty - y
    dist = math.hypot(dx, dy)
    e = wrap_angle(math.atan2(dy, dx) - yaw)

    # Advance waypoint if close enough
    if dist < 0.35 and _wp_idx < len(_path) - 1:
        _wp_idx += 1
        tx, ty = _path[_wp_idx]
        dx, dy = tx - x, ty - y
        dist = math.hypot(dx, dy)
        e = wrap_angle(math.atan2(dy, dx) - yaw)

    # Command according to the proven method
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