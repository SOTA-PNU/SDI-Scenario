# [EDIT REGION] mission controller - modify ONLY this block
# ===========================================================================
import json as _probe_json
import time as _probe_time

_PROBE_F = open(os.environ["B514_PROBE_OUT"], "x", buffering=1)
_PROBE = {"path": None, "i": 1, "tick": -1, "cmd": (0.0, 0.0)}


def _probe_plan():
    res, need = 0.5, 1.0
    x0, x1, y0, y1 = WALLS
    nx, ny = int((x1 - x0) / res), int((y1 - y0) / res)
    pt = lambda c: (x0 + (c[0] + 0.5) * res, y0 + (c[1] + 0.5) * res)
    cell = lambda p: (int((p[0] - x0) / res), int((p[1] - y0) / res))
    start, goal = cell(START), cell(GOAL)
    costs, came, opened, free_cache = {start: 0.0}, {start: None}, [(0.0, start)], {}
    def free(c):
        if c not in free_cache:
            free_cache[c] = (0 <= c[0] < nx and 0 <= c[1] < ny
                             and map_clearance(*pt(c)) >= need)
        return free_cache[c]
    while opened:
        _, c = heapq.heappop(opened)
        if c == goal:
            break
        for di in (-1, 0, 1):
            for dj in (-1, 0, 1):
                n = c[0] + di, c[1] + dj
                if n == c or not free(n) or segment_clearance(pt(c), pt(n)) < need:
                    continue
                nc = costs[c] + math.hypot(di, dj) * res
                if nc < costs.get(n, float("inf")):
                    costs[n], came[n] = nc, c
                    heapq.heappush(opened, (nc + math.hypot(n[0] - goal[0], n[1] - goal[1]) * res, n))
    if goal not in came:
        raise RuntimeError("static-map A* found no path")
    path, c = [tuple(GOAL[:2])], goal
    while c is not None:
        path.append(pt(c))
        c = came[c]
    path = [tuple(START[:2])] + path[::-1]
    # Greedy line-of-sight simplification, always verified against the map.
    simple, i = [path[0]], 0
    while i < len(path) - 1:
        j = len(path) - 1
        while j > i + 1 and segment_clearance(path[i], path[j]) < need:
            j -= 1
        simple.append(path[j])
        i = j
    if any(segment_clearance(p, q) < need for p, q in zip(simple, simple[1:])):
        raise RuntimeError("static-map path has insufficient clearance")
    return simple


def _probe_follow(pose):
    x, y, yaw = pose
    p = _PROBE["path"]
    while _PROBE["i"] < len(p) - 1 and math.hypot(p[_PROBE["i"]][0] - x, p[_PROBE["i"]][1] - y) < 0.35:
        _PROBE["i"] += 1
    tx, ty = p[_PROBE["i"]]
    dist = math.hypot(tx - x, ty - y)
    e = math.atan2(math.sin(math.atan2(ty - y, tx - x) - yaw), math.cos(math.atan2(ty - y, tx - x) - yaw))
    v, w = (0.0 if abs(e) > 0.35 else min(0.3, 0.5 * dist + 0.1)), max(-0.4, min(0.4, 1.5 * e))
    return v, w, (tx, ty)


_GATE_TIMES = open(os.environ["B518_TIMINGS_OUT"], "x", buffering=1)


def _gate_follow(pose):
    """Approach, align inside 0.5m, then request checked stop inside 0.15rad."""
    dist_goal = math.hypot(pose[0] - GOAL[0], pose[1] - GOAL[1])
    yaw_error = math.atan2(math.sin(GOAL[2] - pose[2]), math.cos(GOAL[2] - pose[2]))
    if dist_goal <= 0.5:
        aligned = abs(yaw_error) <= 0.15
        w = 0.0 if aligned else max(-0.4, min(0.4, 1.5 * yaw_error))
        return 0.0, w, GOAL[:2], aligned
    v, w, target = _probe_follow(pose)
    return v, w, target, False


def controller(t, pose, env):
    try:
        if _PROBE["path"] is None:
            planned = _probe_plan()
            path_check = check_path(planned)
            if path_check["first_bad_segment"] is not None:
                raise RuntimeError("gate planned path fails check_path: " + _probe_json.dumps(path_check))
            _PROBE["path"], _PROBE["path_check"] = planned, path_check
            print("DBG gate path_check " + _probe_json.dumps(path_check))
        v, w, target, aligned = _gate_follow(pose)
        before = _probe_time.perf_counter_ns()
        cv, cw, info = choose_command(v, w, target)
        elapsed_ms = (_probe_time.perf_counter_ns() - before) / 1e6
        _GATE_TIMES.write(_probe_json.dumps({"t": t, "ms": elapsed_ms}) + "\n")
        assert math.isfinite(cv) and math.isfinite(cw), "invalid choose_command output"
        assert isinstance(info, dict) and info.get("chosen"), "missing choose_command info"
        tick = int((t + 1e-6) / 0.1)
        done = aligned and cv == 0.0 and cw == 0.0
        if tick != _PROBE["tick"] or done:
            _PROBE["tick"] = tick
            _PROBE_F.write(_probe_json.dumps({"t": t, "pose": list(pose),
                "objects": observed_objects(), "scan_points_t": dict(_BASE_OBJ_ST.get("pts_t", {})),
                "nominal": [v, w], "target_xy": list(target), "command": [cv, cw],
                "info": info, "choose_ms": elapsed_ms, "done": done,
                "tracking_error": _BASE_OBJ_ST["error"], "error": None}) + "\n")
        return cv, cw, done
    except Exception as exc:
        _PROBE_F.write(_probe_json.dumps({"t": t, "error": repr(exc)}) + "\n")
        raise


