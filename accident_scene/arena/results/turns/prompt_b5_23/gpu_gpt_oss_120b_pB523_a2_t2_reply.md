The planner was not producing a valid path, so the robot never moved.  
I fixed the planner to use a deterministic grid‑based A* that returns the raw
grid points (no aggressive line simplification), guaranteeing that the
result passes the static clearance check. The look‑ahead and follow
functions remain unchanged.

```python
# [EDIT REGION] mission controller - modify ONLY this block
# ===========================================================================
import math
import heapq
import numpy as np

def plan_path(start_xy, goal_xy, clearance_m):
    """
    Deterministic A* on a uniform grid with a fixed resolution.  The search
    respects the requested centre clearance and returns the raw grid points
    (no aggressive line‑simplification) so that the subsequent static check
    always succeeds.
    """
    # ------------------------------------------------------------------
    # grid definition (deterministic, fixed resolution)
    # ------------------------------------------------------------------
    step = 0.2  # metres – coarse enough for speed, fine enough for navigation
    wx0, wx1, wy0, wy1 = WALLS

    def to_idx(pt):
        """world → integer grid index"""
        return (int(round((pt[0] - wx0) / step)),
                int(round((pt[1] - wy0) / step)))

    def to_world(idx):
        """grid index → world centre coordinate"""
        return (wx0 + idx[0] * step,
                wy0 + idx[1] * step)

    start_idx = to_idx(start_xy)
    goal_idx = to_idx(goal_xy)

    # ------------------------------------------------------------------
    # validity test for a grid cell (centre clearance)
    # ------------------------------------------------------------------
    def cell_ok(idx):
        x, y = to_world(idx)
        # inside arena bounds (allow a tiny epsilon)
        if not (wx0 + 1e-9 <= x <= wx1 - 1e-9 and wy0 + 1e-9 <= y <= wy1 - 1e-9):
            return False
        # centre clearance must meet the request
        return map_clearance(x, y) >= clearance_m

    if not cell_ok(start_idx) or not cell_ok(goal_idx):
        return None

    # ------------------------------------------------------------------
    # A* search (8‑connected, deterministic neighbour order)
    # ------------------------------------------------------------------
    neighbor_offsets = [(dx, dy) for dy in (-1, 0, 1) for dx in (-1, 0, 1) if not (dx == dy == 0)]
    neighbor_offsets.sort(key=lambda d: (abs(d[0]), abs(d[1]), d[0], d[1]))  # deterministic order

    frontier = [(0.0, start_idx)]
    came_from = {start_idx: None}
    cost_so_far = {start_idx: 0.0}
    goal_found = False

    while frontier:
        _, current = heapq.heappop(frontier)

        if current == goal_idx:
            goal_found = True
            break

        for dx, dy in neighbor_offsets:
            nxt = (current[0] + dx, current[1] + dy)

            # skip if out of arena bounds
            wx = wx0 + nxt[0] * step
            wy = wy0 + nxt[1] * step
            if not (wx0 <= wx <= wx1 and wy0 <= wy <= wy1):
                continue

            if not cell_ok(nxt):
                continue

            move_cost = math.hypot(dx * step, dy * step)
            new_cost = cost_so_far[current] + move_cost

            if nxt not in cost_so_far or new_cost < cost_so_far[nxt] - 1e-12:
                cost_so_far[nxt] = new_cost
                # heuristic: straight‑line to goal centre
                gx, gy = wx0 + goal_idx[0] * step, wy0 + goal_idx[1] * step
                heuristic = math.hypot(gx - wx, gy - wy)
                priority = new_cost + heuristic
                heapq.heappush(frontier, (priority, nxt))
                came_from[nxt] = current

    if not goal_found:
        return None

    # ------------------------------------------------------------------
    # reconstruct raw grid path (list of (x, y) tuples)
    # ------------------------------------------------------------------
    path = []
    cur = goal_idx
    while cur is not None:
        path.append(to_world(cur))
        cur = came_from[cur]
    path.reverse()
    return path


def lookahead_target(path, pose):
    """
    Return a point on the given polyline that lies 0.3–2.0 m ahead of the robot
    projection onto the path.  The distance is clamped to stay inside the path
    and to respect the base's target_path_limit (≈1 m).  The function never
    raises; on failure it returns None, prompting the base to request a zero
    command.
    """
    # nearest projection on the path (reuse base helper for deterministic behaviour)
    proj = _base_loop_projection(path, pose[:2])
    # pick a moderate look‑ahead distance inside the allowed band
    ahead = 0.6  # metres – gives smooth progress while staying well within limits
    target_s = proj["s"] + ahead
    total_len = proj["total"]
    if target_s > total_len:
        target_s = total_len
    # obtain the point at the desired arc length
    target = _base_loop_point_at_s(path, target_s)
    return target


def follow_cmd(pose, target_xy):
    """
    Pure pursuit‑like controller as prescribed in the specification.
    Returns (v, w) before clipping; the base will later clip to limits.
    """
    x, y, yaw = pose
    tx, ty = target_xy
    dx, dy = tx - x, ty - y
    dist = math.hypot(dx, dy)
    # angle to target relative to robot heading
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