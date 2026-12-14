```python
# [EDIT REGION] mission controller - modify ONLY this block
# ===========================================================================

import math, heapq
from collections import deque

# ----------------------------------------------------------------------
# Global state (persist across controller calls)
# ----------------------------------------------------------------------
_PATH = None          # List of (x, y) waypoints from START to GOAL
_WP_IDX = 0           # Index of the current waypoint in _PATH
_WAITING = False      # True while we are waiting for a moving obstacle
_WAIT_START = 0.0     # Time when waiting started

# ----------------------------------------------------------------------
# Tunable parameters
# ----------------------------------------------------------------------
_GRID_RES = 0.5        # Grid resolution (m) for static‑map planning
_MIN_CLEAR = 0.8      # Minimum clearance from static map for any path segment (m)
_OBS_SAFE_DIST = 0.6  # Distance at which a moving obstacle is considered too close (m)
_OBS_CORRIDOR = 0.3   # Max distance from the line to a waypoint to treat as “crossing” (m)

# ----------------------------------------------------------------------
# Helper: A* on a coarse grid respecting static‑map clearance
# ----------------------------------------------------------------------
def _plan_path(start, goal):
    """Return a list of (x, y) points from start to goal, or [] on failure."""
    x_min, x_max, y_min, y_max = WALLS
    # shrink bounds by the required clearance
    x_min += _MIN_CLEAR
    x_max -= _MIN_CLEAR
    y_min += _MIN_CLEAR
    y_max -= _MIN_CLEAR

    def to_idx(x, y):
        ix = int(round((x - x_min) / _GRID_RES))
        iy = int(round((y - y_min) / _GRID_RES))
        return ix, iy

    def to_xy(ix, iy):
        return x_min + ix * _GRID_RES, y_min + iy * _GRID_RES

    sx, sy = start[0], start[1]
    gx, gy = goal[0], goal[1]
    s_idx = to_idx(sx, sy)
    g_idx = to_idx(gx, gy)

    open_set = []
    heapq.heappush(open_set, (0.0, s_idx))
    came_from = {}
    g_score = {s_idx: 0.0}
    # 8‑connected moves
    moves = [(1, 0), (-1, 0), (0, 1), (0, -1),
             (1, 1), (1, -1), (-1, 1), (-1, -1)]

    while open_set:
        _, current = heapq.heappop(open_set)
        if current == g_idx:
            # reconstruct path
            path = []
            cur = current
            while cur != s_idx:
                path.append(to_xy(*cur))
                cur = came_from[cur]
            path.append(to_xy(*s_idx))
            path.reverse()
            return path

        cx, cy = current
        cxw, cyw = to_xy(cx, cy)

        for dx, dy in moves:
            nx, ny = cx + dx, cy + dy
            nxw, nyw = to_xy(nx, ny)

            # bounds check
            if not (x_min <= nxw <= x_max and y_min <= nyw <= y_max):
                continue

            # clearance check for the whole segment
            if segment_clearance((cxw, cyw), (nxw, nyw)) < _MIN_CLEAR:
                continue

            tentative_g = g_score[current] + math.hypot(dx, dy) * _GRID_RES
            neighbor = (nx, ny)
            if tentative_g < g_score.get(neighbor, float('inf')):
                came_from[neighbor] = current
                g_score[neighbor] = tentative_g
                # heuristic = Euclidean distance to goal
                hx, hy = to_xy(*g_idx)
                f = tentative_g + math.hypot(hx - nxw, hy - nyw)
                heapq.heappush(open_set, (f, neighbor))

    # planning failed
    return []

# ----------------------------------------------------------------------
# Geometry helpers
# ----------------------------------------------------------------------
def _world_to_robot(pts_world, pose):
    """Transform Nx2 world points into the robot frame (inverse of to_world)."""
    if pts_world.shape[0] == 0:
        return pts_world
    x, y, yaw = pose
    c, s = math.cos(-yaw), math.sin(-yaw)
    dx = pts_world[:, 0] - x
    dy = pts_world[:, 1] - y
    rx = c * dx - s * dy
    ry = s * dx + c * dy
    return np.stack([rx, ry], axis=1)

def _point_to_segment_dist(pt, a, b):
    """Minimum distance from point pt to segment a‑b (all (x,y) tuples)."""
    ax, ay = a
    bx, by = b
    px, py = pt
    vx, vy = bx - ax, by - ay
    wx, wy = px - ax, py - ay
    c1 = vx * wx + vy * wy
    if c1 <= 0:
        return math.hypot(px - ax, py - ay)
    c2 = vx * vx + vy * vy
    if c2 <= c1:
        return math.hypot(px - bx, py - by)
    b_frac = c1 / c2
    projx = ax + b_frac * vx
    projy = ay + b_frac * vy
    return math.hypot(px - projx, py - projy)

# ----------------------------------------------------------------------
# Main controller
# ----------------------------------------------------------------------
def controller(t, pose, env):
    global _PATH, _WP_IDX, _WAITING, _WAIT_START

    # --------------------------------------------------------------
    # One‑time static path planning
    # --------------------------------------------------------------
    if _PATH is None:
        _PATH = _plan_path(pose, GOAL)
        if not _PATH:
            print("DBG path planning failed")
            return 0.0, 0.0, False
        # first waypoint after the current pose
        _WP_IDX = 1
        print(f"DBG path points {len(_PATH)} first {_PATH[0]} last {_PATH[-1]}")

    # --------------------------------------------------------------
    # Determine current navigation target
    # --------------------------------------------------------------
    if _WP_IDX >= len(_PATH):
        # ----------------------------------------------------------
        # Goal alignment phase (same logic as the reference controller)
        # ----------------------------------------------------------
        gx, gy, gyaw = GOAL
        dx, dy = gx - pose[0], gy - pose[1]
        dist = math.hypot(dx, dy)

        if dist > 0.25:
            target_x, target_y = gx, gy
        else:
            e = (gyaw - pose[2] + math.pi) % (2 * math.pi) - math.pi
            w = max(-0.4, min(0.4, 1.5 * e))
            if abs(e) < 0.05:
                return 0.0, 0.0, True
            return 0.0, w, False
    else:
        target_x, target_y = _PATH[_WP_IDX]

    # --------------------------------------------------------------
    # Sensor processing – look for moving (unmapped) points
    # --------------------------------------------------------------
    front = lidar2d_points('front')
    back = lidar2d_points('back')
    pts_robot = np.vstack([front, back]) if front.size or back.size else np.zeros((0, 2))
    pts_world = to_world(pts_robot, pose)               # note: scan was taken a bit earlier
    moving_pts = unmapped_points(pts_world, margin=0.2) # points that belong to dynamic objects

    # --------------------------------------------------------------
    # Is there a dynamic obstacle directly in front?
    # --------------------------------------------------------------
    robot_frame_pts = _world_to_robot(moving_pts, pose)
    close_front = False
    if robot_frame_pts.shape[0]:
        mask = (robot_frame_pts[:, 0] > -0.1) & (np.hypot(robot_frame_pts[:, 0],
                                                         robot_frame_pts[:, 1]) < _OBS_SAFE_DIST)
        close_front = mask.any()

    # --------------------------------------------------------------
    # Does a dynamic obstacle intersect the line to the current waypoint?
    # --------------------------------------------------------------
    crossing = False
    if moving_pts.shape[0]:
        for pt in moving_pts:
            d = _point_to_segment_dist(pt, (pose[0], pose[1]), (target_x, target_y))
            if d < _OBS_CORRIDOR:
                # ensure the point lies between robot and waypoint (dot product test)
                vec_wp = np.array([target_x - pose[0], target_y - pose[1]])
                vec_pt = np.array([pt[0] - pose[0], pt[1] - pose[1]])
                if np.dot(vec_wp, vec_pt) > 0:
                    crossing = True
                    break

    # --------------------------------------------------------------
    # Waiting logic – stop until the dynamic obstacle disappears
    # --------------------------------------------------------------
    if _WAITING:
        if not (close_front or crossing):
            _WAITING = False
            print(f"DBG wait cleared at t={t:.2f}")
    else:
        if close_front or crossing:
            _WAITING = True
            _WAIT_START = t
            print(f"DBG start wait t={t:.2f} close_front={close_front} crossing={crossing} pts={len(moving_pts)}")

    if _WAITING:
        return 0.0, 0.0, False   # stay still

    # --------------------------------------------------------------
    # Waypoint‑following (the reference pursuit law)
    # --------------------------------------------------------------
    dx, dy = target_x - pose[0], target_y - pose[1]
    dist = math.hypot(dx, dy)
    angle_to_target = math.atan2(dy, dx)
    e = (angle_to_target - pose[2] + math.pi) % (2 * math.pi) - math.pi

    # Advance to next waypoint if we are close enough (except final goal handled above)
    if _WP_IDX < len(_PATH) and dist < 0.35:
        _WP_IDX += 1
        print(f"DBG reached wp {_WP_IDX} at t={t:.2f}")
        return 0.0, 0.0, False

    if abs(e) > 0.35:
        v = 0.0
        w = max(-0.4, min(0.4, 1.5 * e))
    else:
        v = min(0.3, 0.5 * dist + 0.1)
        w = max(-0.4, min(0.4, 1.5 * e))

    print(f"DBG t={t:.2f} pose={pose[:2]} wp={_WP_IDX} target=({target_x:.2f},{target_y:.2f}) "
          f"dist={dist:.2f} e={e:.2f} v={v:.2f} w={w:.2f} waiting={_WAITING}")
    return v, w, False

# ========================= [END EDIT REGION] ===============================
```