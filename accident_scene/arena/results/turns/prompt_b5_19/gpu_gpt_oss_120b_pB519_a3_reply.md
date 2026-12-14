```python
# [EDIT REGION] mission controller - modify ONLY this block
# ===========================================================================

import math
import heapq
from collections import deque

# ---------- Global state ----------
_path_points = None          # List of (x, y) waypoints from start to goal
_wp_index = 0                # Index of the next waypoint to head for
_block_start = None          # Time when a continuous map‑blocking stop began

# ---------- Helper utilities ----------
def wrap_angle(a):
    """Wrap angle to [-π, π]."""
    return math.atan2(math.sin(a), math.cos(a))


def heuristic(a, b):
    """Euclidean distance heuristic for A*."""
    return math.hypot(a[0] - b[0], a[1] - b[1])


def grid_from_world(x, y, res):
    """Convert world coordinates to integer grid indices."""
    return int(round(x / res)), int(round(y / res))


def world_from_grid(ix, iy, res):
    """Convert grid indices back to world coordinates (cell centre)."""
    return ix * res, iy * res


def a_star(start, goal, res=0.2, clearance=0.5):
    """
    Deterministic A* on a uniform square grid.

    start, goal – (x, y) world coordinates.
    res – grid cell size (m).
    clearance – minimum required segment clearance (m) between cell centres.
    Returns a list of world points (including start and goal) or None.
    """
    sx, sy = grid_from_world(*start, res)
    gx, gy = grid_from_world(*goal, res)

    # 8‑connected neighbourhood, ordered to guarantee deterministic ties
    neigh = [(-1, 0), (1, 0), (0, -1), (0, 1),
             (-1, -1), (-1, 1), (1, -1), (1, 1)]

    open_set = [(0.0, (sx, sy))]
    came_from = {}
    g_score = {(sx, sy): 0.0}
    f_score = {(sx, sy): heuristic(start, goal)}

    while open_set:
        _, current = heapq.heappop(open_set)
        if current == (gx, gy):
            # reconstruct
            path = [(gx, gy)]
            while current in came_from:
                current = came_from[current]
                path.append(current)
            path.reverse()
            return [world_from_grid(ix, iy, res) for ix, iy in path]

        cx, cy = current
        for dx, dy in neigh:
            nx, ny = cx + dx, cy + dy
            # world coordinates of neighbour centre
            wx, wy = world_from_grid(nx, ny, res)
            # check segment clearance from current centre to neighbour centre
            if segment_clearance((cx * res, cy * res), (wx, wy)) < clearance:
                continue
            tentative_g = g_score[current] + math.hypot(dx, dy) * res
            if (nx, ny) not in g_score or tentative_g < g_score[(nx, ny)] - 1e-12:
                came_from[(nx, ny)] = current
                g_score[(nx, ny)] = tentative_g
                f = tentative_g + heuristic((wx, wy), goal)
                f_score[(nx, ny)] = f
                heapq.heappush(open_set, (f, (nx, ny)))
    return None


def simplify_path(raw_pts, clearance=0.5):
    """
    Greedy line‑of‑sight simplification using segment_clearance.
    Returns a reduced list of points that still satisfies clearance.
    """
    if len(raw_pts) <= 2:
        return raw_pts[:]

    simplified = [raw_pts[0]]
    anchor = raw_pts[0]

    for pt in raw_pts[1:]:
        if segment_clearance(anchor, pt) >= clearance:
            # keep extending
            continue
        # cannot reach pt directly – lock previous point as new anchor
        prev = raw_pts[raw_pts.index(pt) - 1]
        simplified.append(prev)
        anchor = prev

    simplified.append(raw_pts[-1])
    return simplified


def plan_path(start_xy, goal_xy, clearance=0.5):
    """
    Compute a collision‑free polyline from start to goal.
    Returns a list of (x, y) points or None if planning fails.
    """
    raw = a_star(start_xy, goal_xy, res=0.2, clearance=clearance)
    if raw is None:
        return None
    simple = simplify_path(raw, clearance=clearance)
    # final verification with the official path checker
    chk = check_path(simple, margin_m=0.25)
    if chk["first_bad_segment"] is not None or chk["min_gap_map"] < 0.0:
        return None
    return simple


# ---------- Main controller ----------
def controller(t, pose, env):
    """
    Follow a pre‑computed A* path, re‑plan if the robot is blocked for >10 s,
    and defer to choose_command() for all motion safety decisions.
    """
    global _path_points, _wp_index, _block_start

    # keep pose history for tracking (required by base)
    _BASE_DBG_STATE["t"] = t
    _BASE_POSES.append((t, pose[0], pose[1], pose[2]))
    while _BASE_POSES and t - _BASE_POSES[0][0] > 1.0:
        _BASE_POSES.pop(0)

    # ------------------------------------------------------------------
    # 1️⃣  Path planning (once or after a long blockage)
    # ------------------------------------------------------------------
    if _path_points is None:
        _path_points = plan_path((pose[0], pose[1]), (GOAL[0], GOAL[1]), clearance=0.5)
        if _path_points is None:
            print(f"DBG path planning failed at t={t:.2f}")
            # No viable path – stay still
            return 0.0, 0.0, False
        _wp_index = 0
        print(f"DBG path planned with {len(_path_points)} points at t={t:.2f}")

    # ------------------------------------------------------------------
    # 2️⃣  Detect prolonged map blockage and trigger re‑planning
    # ------------------------------------------------------------------
    # We look at the info returned by choose_command to see whether the
    # *follow* candidate is blocked by the map (t_hit_map not None).
    # When the controller keeps receiving a stop for >10 s we recompute.
    need_replan = False
    # (the actual detection happens after we call choose_command – see below)

    # ------------------------------------------------------------------
    # 3️⃣  Waypoint selection
    # ------------------------------------------------------------------
    # Advance waypoint index if we are close enough to the current target.
    while _wp_index < len(_path_points):
        tx, ty = _path_points[_wp_index]
        if math.hypot(tx - pose[0], ty - pose[1]) < 0.2:
            _wp_index += 1
        else:
            break

    # If we have exhausted all waypoints, treat goal as reached (alignment handled later)
    if _wp_index >= len(_path_points):
        target_xy = (GOAL[0], GOAL[1])
    else:
        target_xy = _path_points[_wp_index]

    # ------------------------------------------------------------------
    # 4️⃣  Follow‑the‑waypoint law (as described in the prompt)
    # ------------------------------------------------------------------
    x, y, yaw = pose
    dx, dy = target_xy[0] - x, target_xy[1] - y
    dist = math.hypot(dx, dy)
    e = wrap_angle(math.atan2(dy, dx) - yaw)

    if abs(e) > 0.35:
        v_follow, w_follow = 0.0, max(-0.4, min(0.4, 1.5 * e))
    else:
        v_follow = min(0.3, 0.5 * dist + 0.1)
        w_follow = max(-0.4, min(0.4, 1.5 * e))

    # ------------------------------------------------------------------
    # 5️⃣  Goal‑alignment handling (overrides normal waypoint following)
    # ------------------------------------------------------------------
    d_goal = math.hypot(GOAL[0] - x, GOAL[1] - y)
    e_yaw = wrap_angle(GOAL[2] - yaw)

    if d_goal <= 0.5:
        # Align orientation first, then stop
        if abs(e_yaw) > 0.15:
            v_align, w_align, info = choose_command(0.0,
                                                    max(-0.4, min(0.4, 1.5 * e_yaw)),
                                                    (GOAL[0], GOAL[1]))
            return v_align, w_align, False
        else:
            v_stop, w_stop, info = choose_command(0.0, 0.0, (GOAL[0], GOAL[1]))
            if v_stop == 0.0 and w_stop == 0.0:
                return 0.0, 0.0, True
            return v_stop, w_stop, False

    # ------------------------------------------------------------------
    # 6️⃣  Let choose_command handle safety (obstacle avoidance, waiting, etc.)
    # ------------------------------------------------------------------
    v_cmd, w_cmd, info = choose_command(v_follow, w_follow, target_xy)

    # ------------------------------------------------------------------
    # 7️⃣  Detect long map blockage (stop because follow is blocked)
    # ------------------------------------------------------------------
    follow_info = info["candidates"]["follow"]
    follow_blocked = (info["chosen"] == "stop" and follow_info["t_hit_map"] is not None)

    if follow_blocked:
        if _block_start is None:
            _block_start = t
        elif t - _block_start > 10.0:
            # Re‑plan from the current pose with a slightly larger safety margin
            new_path = plan_path((pose[0], pose[1]), (GOAL[0], GOAL[1]), clearance=0.55)
            if new_path:
                _path_points = new_path
                _wp_index = 0
                print(f"DBG re‑plan triggered at t={t:.2f}, new path has {len(new_path)} pts")
            _block_start = None
    else:
        _block_start = None

    return v_cmd, w_cmd, False


# ========================= [END EDIT REGION] ===============================
```