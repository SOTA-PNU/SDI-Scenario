```python
# [EDIT REGION] mission controller - modify ONLY this block
# ===========================================================================

import math
import heapq
import numpy as np

# ---------- helper utilities ----------
def _wrap_angle(a):
    """Wrap angle to [-π, π]."""
    return math.atan2(math.sin(a), math.cos(a))


def _clamp(v, lo, hi):
    return max(lo, min(hi, v))


# ---------- path planning ----------
# Global cache for the static path
_PATH = None          # list of (x, y) points from START to GOAL
_PATH_IDX = 0         # next waypoint index to head for
_SAFETY_MARGIN = 0.60  # required clearance from any map object (m)


def _plan_path():
    """Compute a static collision‑free polyline from START to GOAL using a visibility graph."""
    global _PATH, _PATH_IDX

    # collect free‑space nodes: start, goal, and offset corners of all map rectangles
    nodes = [(START[0], START[1]), (GOAL[0], GOAL[1])]
    rects = map_rects()          # (K,4): xmin,xmax,ymin,ymax
    for (xmin, xmax, ymin, ymax) in rects:
        cx, cy = (xmin + xmax) * 0.5, (ymin + ymax) * 0.5
        # four corners, nudged a little outward so they lie in free space
        for (cxn, cyn) in ((xmin, ymin), (xmin, ymax), (xmax, ymin), (xmax, ymax)):
            # direction from rectangle centre to corner
            dx, dy = cxn - cx, cyn - cy
            norm = math.hypot(dx, dy) or 1.0
            # offset 0.2 m outward
            off = 0.20
            nx, ny = cxn + off * dx / norm, cyn + off * dy / norm
            # keep only points that are inside the arena walls and have some clearance
            if map_clearance(nx, ny) > 0.0:
                nodes.append((nx, ny))

    # build visibility edges (undirected)
    N = len(nodes)
    edges = [[] for _ in range(N)]
    for i in range(N):
        pi = nodes[i]
        for j in range(i + 1, N):
            pj = nodes[j]
            # quick bounding‑box test: if the segment is longer than the arena, skip
            # (not really needed but cheap)
            if segment_clearance(pi, pj) >= _SAFETY_MARGIN:
                d = math.hypot(pj[0] - pi[0], pj[1] - pi[1])
                edges[i].append((j, d))
                edges[j].append((i, d))

    # Dijkstra from start (index 0) to goal (index 1)
    start_idx, goal_idx = 0, 1
    dist = [math.inf] * N
    prev = [-1] * N
    dist[start_idx] = 0.0
    heap = [(0.0, start_idx)]
    while heap:
        d, u = heapq.heappop(heap)
        if d > dist[u]:
            continue
        if u == goal_idx:
            break
        for v, w in edges[u]:
            nd = d + w
            if nd < dist[v]:
                dist[v] = nd
                prev[v] = u
                heapq.heappush(heap, (nd, v))

    # reconstruct path
    if dist[goal_idx] == math.inf:
        # no path found – fall back to direct line (will be unsafe)
        _PATH = [(START[0], START[1]), (GOAL[0], GOAL[1])]
    else:
        rev = []
        cur = goal_idx
        while cur != -1:
            rev.append(nodes[cur])
            cur = prev[cur]
        _PATH = list(reversed(rev))

    _PATH_IDX = 1   # first waypoint after the start point
    # DBG: report basic path stats
    seg_mins = [segment_clearance(_PATH[i], _PATH[i + 1]) for i in range(len(_PATH) - 1)]
    min_clear = min(seg_mins) if seg_mins else float('inf')
    total_len = sum(math.hypot(_PATH[i + 1][0] - _PATH[i][0],
                               _PATH[i + 1][1] - _PATH[i][1]) for i in range(len(_PATH) - 1))
    print(f"DBG path pts={len(_PATH)} len={total_len:.2f} min_clear={min_clear:.2f}")


def _next_target(pose):
    """Return the current waypoint the robot should head for."""
    global _PATH_IDX
    if _PATH is None:
        _plan_path()

    # advance index if we are close enough to the current waypoint
    while _PATH_IDX < len(_PATH):
        tx, ty = _PATH[_PATH_IDX]
        dx, dy = tx - pose[0], ty - pose[1]
        if math.hypot(dx, dy) < 0.35:   # within pass‑through radius
            _PATH_IDX += 1
            continue
        break

    # if we have exhausted waypoints, head for the final GOAL position
    if _PATH_IDX >= len(_PATH):
        return GOAL[:2]
    return _PATH[_PATH_IDX]


# ---------- main controller ----------
def controller(t, pose, env):
    """Follow a pre‑computed safe path while delegating dynamic‑obstacle handling to choose_command."""
    # keep the global pose history up‑to‑date (base already does this before calling us)
    # (nothing to do here – the harness updates _BASE_POSES)

    # compute the target point on the static path
    target_xy = _next_target(pose)

    x, y, yaw = pose
    dx, dy = target_xy[0] - x, target_xy[1] - y
    dist = math.hypot(dx, dy)
    angle_to_target = math.atan2(dy, dx)
    e = _wrap_angle(angle_to_target - yaw)

    # final‑goal alignment handling
    at_goal = (abs(x - GOAL[0]) < 0.25 and abs(y - GOAL[1]) < 0.25)
    if at_goal:
        # rotate in place to match goal yaw
        e_goal = _wrap_angle(GOAL[2] - yaw)
        v_f, w_f = 0.0, _clamp(1.5 * e_goal, -0.4, 0.4)
        # ask choose_command for the zero‑velocity stop condition
        v, w, info = choose_command(v_f, w_f, GOAL[:2])
        # if the chosen command is truly zero we can finish
        if abs(v) < 1e-6 and abs(w) < 1e-6 and abs(e_goal) < 0.05:
            return 0.0, 0.0, True
        return v, w, False

    # normal path‑following law (same as the reference in the prompt)
    if abs(e) > 0.35:
        v_f, w_f = 0.0, _clamp(1.5 * e, -0.4, 0.4)
    else:
        v_f = min(0.3, 0.5 * dist + 0.1)
        w_f = _clamp(1.5 * e, -0.4, 0.4)

    # hand the command to the safety layer
    v, w, info = choose_command(v_f, w_f, target_xy)

    # optional debug line – will be throttled by the harness
    print(f"DBG ctrl t={t:.2f} pose=({x:.2f},{y:.2f},{yaw:.2f}) target=({target_xy[0]:.2f},{target_xy[1]:.2f})"
          f" v_f={v_f:.2f} w_f={w_f:.2f} chosen=({v:.2f},{w:.2f})")

    return v, w, False


# ========================= [END EDIT REGION] ===============================
```