```python
# [EDIT REGION] mission controller - modify ONLY this block
# ===========================================================================

import heapq
import random
import numpy as np

# Global state for path planning and following
_PATH = None               # List of (x, y) waypoints from START to GOAL
_PATH_IDX = 0              # Index of the current waypoint we are heading for
_PATH_COMPUTED = False     # Flag to avoid replanning each step


def _clamp(val, lo, hi):
    return max(lo, min(hi, val))


def _plan_path():
    """Compute a collision‑free polyline from START to GOAL using a simple grid graph.

    The algorithm:
    1. Sample a coarse grid inside the arena, keep cells whose centre is at
       least 0.5 m away from any static map object (including walls).
    2. Build an undirected graph connecting neighbours whose Euclidean distance
       is ≤ 1.5 m and whose straight segment also respects the 0.5 m clearance.
    3. Run Dijkstra to obtain the shortest‑distance path.
    4. Greedy shortcut the resulting polyline while still respecting clearance.
    """
    # ----- 1. grid sampling -------------------------------------------------
    wx0, wx1, wy0, wy1 = WALLS
    # required centre clearance (map distance) = robot half‑width + safety margin
    MIN_CLEAR = 0.5  # m
    GRID_STEP = 1.0  # m

    xs = np.arange(wx0 + MIN_CLEAR, wx1 - MIN_CLEAR + 1e-6, GRID_STEP)
    ys = np.arange(wy0 + MIN_CLEAR, wy1 - MIN_CLEAR + 1e-6, GRID_STEP)

    points = []
    for x in xs:
        for y in ys:
            if map_clearance(x, y) >= MIN_CLEAR:
                points.append((float(x), float(y)))

    # ----- 2. add start / goal ---------------------------------------------
    points.append((START[0], START[1]))
    points.append((GOAL[0], GOAL[1]))
    start_idx = len(points) - 2
    goal_idx = len(points) - 1

    # ----- 3. build adjacency list -----------------------------------------
    n = len(points)
    adj = [[] for _ in range(n)]
    MAX_CONN = 1.5 * GRID_STEP  # neighbour radius

    for i in range(n):
        xi, yi = points[i]
        for j in range(i + 1, n):
            xj, yj = points[j]
            if math.hypot(xi - xj, yi - yj) <= MAX_CONN:
                if segment_clearance((xi, yi), (xj, yj)) >= MIN_CLEAR:
                    d = math.hypot(xi - xj, yi - yj)
                    adj[i].append((j, d))
                    adj[j].append((i, d))

    # ----- 4. Dijkstra ------------------------------------------------------
    dist = [float('inf')] * n
    prev = [-1] * n
    dist[start_idx] = 0.0
    heap = [(0.0, start_idx)]

    while heap:
        d, i = heapq.heappop(heap)
        if d > dist[i]:
            continue
        if i == goal_idx:
            break
        for nb, w in adj[i]:
            nd = d + w
            if nd < dist[nb]:
                dist[nb] = nd
                prev[nb] = i
                heapq.heappush(heap, (nd, nb))

    # ----- 5. reconstruct ---------------------------------------------------
    if dist[goal_idx] == float('inf'):
        # fallback: direct line (will be rejected later if unsafe)
        return [(START[0], START[1]), (GOAL[0], GOAL[1])]

    path = []
    cur = goal_idx
    while cur != -1:
        path.append(points[cur])
        cur = prev[cur]
    path.reverse()

    # ----- 6. greedy shortcut ------------------------------------------------
    shortcut = [path[0]]
    i = 0
    while i < len(path) - 1:
        # try to jump as far forward as possible
        j = len(path) - 1
        while j > i + 1:
            if segment_clearance(shortcut[-1], path[j]) >= MIN_CLEAR:
                break
            j -= 1
        shortcut.append(path[j])
        i = j

    # ensure goal is present
    if shortcut[-1] != path[-1]:
        shortcut.append(path[-1])

    return shortcut


def controller(t, pose, env):
    """Main controller: follow a pre‑computed safe path and let choose_command
    handle dynamic obstacles and safety."""
    # record time for DBG handling (base code expects this)
    _BASE_DBG_STATE["t"] = t

    # keep recent poses for the tracking subsystem (handled in _robot_only)
    _BASE_POSES.append((t, pose[0], pose[1], pose[2]))

    # -------------------------------------------------
    # 1️⃣  Plan the static path once at the start
    # -------------------------------------------------
    global _PATH, _PATH_IDX, _PATH_COMPUTED
    if not _PATH_COMPUTED:
        _PATH = _plan_path()
        _PATH_IDX = 0
        _PATH_COMPUTED = True

        # sanity check – print a brief summary for debugging
        cp = check_path(_PATH)
        print(f"DBG path points={len(_PATH)} min_gap_map={cp['min_gap_map']:.3f}")

    # -------------------------------------------------
    # 2️⃣  Advance waypoint index when we are close enough
    # -------------------------------------------------
    while _PATH_IDX < len(_PATH) - 1:
        wx, wy = _PATH[_PATH_IDX]
        if math.hypot(wx - pose[0], wy - pose[1]) < 0.35:   # passed this waypoint
            _PATH_IDX += 1
        else:
            break

    # -------------------------------------------------
    # 3️⃣  Goal handling (alignment & stop)
    # -------------------------------------------------
    d_goal = math.hypot(GOAL[0] - pose[0], GOAL[1] - pose[1])
    e_yaw = math.atan2(math.sin(GOAL[2] - pose[2]), math.cos(GOAL[2] - pose[2]))

    if d_goal <= 0.5:
        # Within the final disc – first align, then stop
        if abs(e_yaw) > 0.15:
            # alignment phase
            v_cmd, w_cmd, _ = choose_command(
                0.0,
                _clamp(1.5 * e_yaw, -0.4, 0.4),
                GOAL[:2],
            )
            return v_cmd, w_cmd, False
        else:
            # final stop phase
            v_cmd, w_cmd, info = choose_command(0.0, 0.0, GOAL[:2])
            done = (v_cmd == 0.0 and w_cmd == 0.0)
            return v_cmd, w_cmd, done

    # -------------------------------------------------
    # 4️⃣  Follow the next waypoint on the path
    # -------------------------------------------------
    # target is the current waypoint (or the goal if we are at the last one)
    target_xy = _PATH[_PATH_IDX]

    # geometric error to the waypoint
    dx = target_xy[0] - pose[0]
    dy = target_xy[1] - pose[1]
    dist = math.hypot(dx, dy)
    e = math.atan2(dy, dx) - pose[2]
    e = math.atan2(math.sin(e), math.cos(e))

    if abs(e) > 0.35:
        # rotate in place until we face the waypoint
        v_follow = 0.0
        w_follow = _clamp(1.5 * e, -0.4, 0.4)
    else:
        # drive forward while keeping a modest turn rate
        v_follow = min(0.3, 0.5 * dist + 0.1)
        w_follow = _clamp(1.5 * e, -0.4, 0.4)

    # -------------------------------------------------
    # 5️⃣  Let the safety layer pick the final command
    # -------------------------------------------------
    v_cmd, w_cmd, _ = choose_command(v_follow, w_follow, target_xy)
    return v_cmd, w_cmd, False


# ========================= [END EDIT REGION] ===============================
```