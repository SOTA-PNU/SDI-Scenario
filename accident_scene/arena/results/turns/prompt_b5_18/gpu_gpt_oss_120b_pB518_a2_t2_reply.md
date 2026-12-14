```python
# [EDIT REGION] mission controller - modify ONLY this block
# ===========================================================================

import random
import math

# Global state for path planning
_PATH = None          # List of (x, y) waypoints from START to GOAL (densified)
_PATH_IDX = 0         # Current waypoint index we are heading to
_PATH_PLANNED = False


def _densify(path, step=0.5):
    """Return a new path with points spaced at most `step` meters apart."""
    if not path:
        return []
    dense = [path[0]]
    for i in range(len(path) - 1):
        p, q = path[i], path[i + 1]
        dx, dy = q[0] - p[0], q[1] - p[1]
        seg_len = math.hypot(dx, dy)
        if seg_len <= step:
            dense.append(q)
            continue
        n = int(math.ceil(seg_len / step))
        for k in range(1, n + 1):
            t = k / n
            dense.append((p[0] + t * dx, p[1] + t * dy))
    return dense


def _plan_path():
    """Plan a collision‑free polyline from START to GOAL using a simple RRT.
    All points and segments must satisfy a clearance of at least 0.5 m
    (map_clearance >= 0.5 m, segment_clearance >= 0.5 m).
    Returns a densified list of (x, y) tuples.
    """
    start = (START[0], START[1])
    goal = (GOAL[0], GOAL[1])

    # Direct line check first
    if segment_clearance(start, goal) >= 0.5:
        return _densify([start, goal])

    # RRT parameters
    max_iter = 3000
    step_len = 1.0  # metres per extension step
    nodes = [start]
    parent = {start: None}
    wx0, wx1, wy0, wy1 = WALLS

    for _ in range(max_iter):
        # Goal bias
        if random.random() < 0.2:
            sample = goal
        else:
            sample = (random.uniform(wx0, wx1), random.uniform(wy0, wy1))

        # Nearest node
        nearest = min(nodes,
                      key=lambda p: (p[0] - sample[0]) ** 2 + (p[1] - sample[1]) ** 2)

        # Direction towards sample
        theta = math.atan2(sample[1] - nearest[1], sample[0] - nearest[0])
        new_pt = (nearest[0] + step_len * math.cos(theta),
                  nearest[1] + step_len * math.sin(theta))

        # Keep inside walls
        if not (wx0 <= new_pt[0] <= wx1 and wy0 <= new_pt[1] <= wy1):
            continue
        # Point clearance
        if map_clearance(new_pt[0], new_pt[1]) < 0.5:
            continue
        # Segment clearance from nearest to new_pt
        if segment_clearance(nearest, new_pt) < 0.5:
            continue

        # Accept new node
        nodes.append(new_pt)
        parent[new_pt] = nearest

        # Try to connect to goal
        if (segment_clearance(new_pt, goal) >= 0.5 and
                map_clearance(goal[0], goal[1]) >= 0.5):
            parent[goal] = new_pt
            # Reconstruct path
            path = []
            cur = goal
            while cur is not None:
                path.append(cur)
                cur = parent[cur]
            path.reverse()
            # Verify whole path with check_path (margin 0.25 → center clearance 0.5)
            cp = check_path(path)
            if cp["first_bad_segment"] is None:
                return _densify(path)

    # Fallback – straight line (may be unsafe, but guarantees a return value)
    return _densify([start, goal])


def _clamp(val, lo, hi):
    return max(lo, min(hi, val))


def controller(t, pose, env):
    """Main controller.
    Uses a pre‑computed densified path and delegates safety to choose_command().
    """
    global _PATH, _PATH_IDX, _PATH_PLANNED

    # Record time for debugging (base expects this variable to be set)
    _BASE_DBG_STATE["t"] = t

    # Compute path once
    if not _PATH_PLANNED:
        _PATH = _plan_path()
        _PATH_IDX = 0
        _PATH_PLANNED = True
        cp = check_path(_PATH)
        print(f"DBG path points={len(_PATH)} min_gap={cp['min_gap_map']:.3f} bad_seg={cp['first_bad_segment']}")

    # Helper: distance between two points
    def _dist(p, q):
        return math.hypot(p[0] - q[0], p[1] - q[1])

    # Goal handling – alignment and stop
    x, y, yaw = pose
    d_goal = math.hypot(GOAL[0] - x, GOAL[1] - y)
    e_yaw = math.atan2(math.sin(GOAL[2] - yaw), math.cos(GOAL[2] - yaw))

    if d_goal <= 0.5:
        if abs(e_yaw) > 0.15:
            v, w, _ = choose_command(
                0.0,
                _clamp(1.5 * e_yaw, -0.4, 0.4),
                GOAL[:2],
            )
            return v, w, False
        v, w, info = choose_command(0.0, 0.0, GOAL[:2])
        done = (abs(v) < 1e-6 and abs(w) < 1e-6)
        return v, w, done

    # Follow the planned densified polyline
    while _PATH_IDX < len(_PATH) - 1 and _dist((x, y), _PATH[_PATH_IDX + 1]) < 0.35:
        _PATH_IDX += 1

    if _PATH_IDX < len(_PATH) - 1:
        target_xy = _PATH[_PATH_IDX + 1]
    else:
        target_xy = (GOAL[0], GOAL[1])

    tx, ty = target_xy
    dist = math.hypot(tx - x, ty - y)
    e = math.atan2(ty - y, tx - x) - yaw
    e = math.atan2(math.sin(e), math.cos(e))

    if abs(e) > 0.35:
        v_follow = 0.0
        w_follow = _clamp(1.5 * e, -0.4, 0.4)
    else:
        v_follow = min(0.3, 0.5 * dist + 0.1)
        w_follow = _clamp(1.5 * e, -0.4, 0.4)

    v, w, _ = choose_command(v_follow, w_follow, target_xy)
    return v, w, False

# ========================= [END EDIT REGION] ===============================
```