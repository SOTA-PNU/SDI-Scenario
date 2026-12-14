```python
# [EDIT REGION] mission controller - modify ONLY this block
# ===========================================================================
import math, heapq

def plan_path(start_xy, goal_xy, clearance_m):
    """Return a list of (x, y) waypoints from *start_xy* to *goal_xy* that satisfy
    the requested centre clearance.  First tries a direct line; if that fails a
    deterministic 8‑connected A* on a fine 0.1 m grid is used.  The returned
    polyline starts exactly at *start_xy* and ends exactly at *goal_xy* (required
    by the base validation).  If no path can be found, ``None`` is returned.
    """
    # 1) direct line shortcut
    if segment_clearance(start_xy, goal_xy) >= clearance_m:
        return [tuple(start_xy), tuple(goal_xy)]

    # 2) grid A* – deterministic resolution and neighbour order
    res = 0.1  # metres per cell
    wx0, wx1, wy0, wy1 = WALLS

    def to_idx(pt):
        ix = int(round((pt[0] - wx0) / res))
        iy = int(round((pt[1] - wy0) / res))
        return ix, iy

    def to_world(ix, iy):
        return wx0 + ix * res, wy0 + iy * res

    start_idx = to_idx(start_xy)
    goal_idx = to_idx(goal_xy)

    # fixed neighbour order for reproducibility
    neigh = [(1, 0), (0, 1), (-1, 0), (0, -1),
             (1, 1), (-1, 1), (-1, -1), (1, -1)]

    open_set = []
    heapq.heappush(open_set, (0.0, start_idx))
    g_score = {start_idx: 0.0}
    came_from = {}

    def heuristic(idx):
        wx, wy = to_world(*idx)
        gx, gy = goal_xy
        return math.hypot(gx - wx, gy - wy)

    while open_set:
        _, current = heapq.heappop(open_set)
        if current == goal_idx:
            # reconstruct world path
            rev = []
            while current in came_from:
                rev.append(current)
                current = came_from[current]
            rev.append(start_idx)
            rev.reverse()
            raw_path = [to_world(ix, iy) for ix, iy in rev]
            # enforce exact start/goal (base checks for exact match)
            raw_path[0] = tuple(start_xy)
            raw_path[-1] = tuple(goal_xy)

            # simple collinear reduction
            if len(raw_path) <= 2:
                reduced = raw_path
            else:
                reduced = [raw_path[0]]
                prev_dir = None
                for a, b in zip(raw_path, raw_path[1:]):
                    cur_dir = (round(b[0] - a[0], 6), round(b[1] - a[1], 6))
                    if prev_dir is None:
                        prev_dir = cur_dir
                    elif cur_dir != prev_dir:
                        reduced.append(a)
                        prev_dir = cur_dir
                reduced.append(raw_path[-1])

            # final validation – let base also validate, but reject obviously bad paths
            if check_path(reduced, margin_m=max(0.0, clearance_m - 0.25))['first_bad_segment'] is None:
                return reduced
            else:
                return None

        # expand neighbours
        cx, cy = to_world(*current)
        for dx, dy in neigh:
            nx, ny = current[0] + dx, current[1] + dy
            wx, wy = to_world(nx, ny)

            # stay inside arena walls
            if not (wx0 <= wx <= wx1 and wy0 <= wy <= wy1):
                continue
            # clearance test for the segment between cells
            if segment_clearance((cx, cy), (wx, wy)) < clearance_m:
                continue

            tentative_g = g_score[current] + math.hypot(wx - cx, wy - cy)
            if (nx, ny) not in g_score or tentative_g < g_score[(nx, ny)]:
                came_from[(nx, ny)] = current
                g_score[(nx, ny)] = tentative_g
                f = tentative_g + heuristic((nx, ny))
                heapq.heappush(open_set, (f, (nx, ny)))

    # no path found
    return None


def lookahead_target(path, pose):
    """Return a point 0.3 – 2.0 m ahead of the robot along *path*.
    Uses the same forward‑target logic as the base loop.  If the path does not
    contain enough remaining length, the robot's current position is returned –
    the base guard will then request a zero command.
    """
    proj = _base_loop_projection(path, pose[:2])
    target = _base_loop_forward_target(path, pose, proj)
    if target is None:
        return (pose[0], pose[1])
    return target


def follow_cmd(pose, target_xy):
    """Pure‑pursuit controller returning (v, w).
    Linear speed is limited to [0, 0.3] m/s and angular speed to
    [‑0.4, 0.4] rad/s.
    """
    x, y, yaw = pose
    tx, ty = target_xy
    dx, dy = tx - x, ty - y
    dist = math.hypot(dx, dy)
    e = math.atan2(dy, dx) - yaw
    e = math.atan2(math.sin(e), math.cos(e))  # wrap to [-π, π]

    if abs(e) > 0.35:
        v = 0.0
    else:
        v = min(0.3, 0.5 * dist + 0.1)

    w = max(-0.4, min(0.4, 1.5 * e))
    return v, w


def controller(t, pose, env):
    return _base_control_loop(t, pose, env)
# ========================= [END EDIT REGION] ===============================
```