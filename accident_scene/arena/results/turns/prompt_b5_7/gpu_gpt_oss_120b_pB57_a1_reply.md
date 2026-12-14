```python
# [EDIT REGION] mission controller - modify ONLY this block
# ===========================================================================

# Global state for the controller
_path = None            # List of (x, y) waypoints from START to GOAL
_wp_idx = 0             # Current waypoint index
_avoid_mode = False     # True while we are actively avoiding a dynamic obstacle
_avoid_target = None    # (x, y) temporary target while avoiding

# ----------------------------------------------------------------------
# Helper functions (only use the allowed imports)
# ----------------------------------------------------------------------
def _euclidean(a, b):
    dx, dy = a[0] - b[0], a[1] - b[1]
    return math.hypot(dx, dy)


def _wrap_angle(a):
    """Wrap angle to [-pi, pi]."""
    return math.atan2(math.sin(a), math.cos(a))


def _clamp(v, lo, hi):
    return max(lo, min(hi, v))


def _build_visibility_graph(margin):
    """Return a list of points (including start/goal) and adjacency list
    where an edge exists iff the straight segment has at least `margin`
    clearance according to `segment_clearance`."""
    # start / goal
    pts = [(START[0], START[1]), (GOAL[0], GOAL[1])]

    # add expanded corners of every map rectangle (static obstacles + mission boxes)
    for (xmin, xmax, ymin, ymax) in map_rects():
        # expand outward by margin
        mx0, mx1 = xmin - margin, xmax + margin
        my0, my1 = ymin - margin, ymax + margin
        pts.extend([
            (mx0, my0), (mx0, my1),
            (mx1, my0), (mx1, my1),
        ])

    # build adjacency list
    n = len(pts)
    adj = [[] for _ in range(n)]
    for i in range(n):
        for j in range(i + 1, n):
            if segment_clearance(pts[i], pts[j]) >= margin:
                d = _euclidean(pts[i], pts[j])
                adj[i].append((j, d))
                adj[j].append((i, d))
    return pts, adj


def _dijkstra(pts, adj, start_idx, goal_idx):
    """Simple Dijkstra to return list of point indices from start to goal."""
    N = len(pts)
    dist = [float('inf')] * N
    prev = [None] * N
    dist[start_idx] = 0.0
    heap = [(0.0, start_idx)]

    while heap:
        d, u = heapq.heappop(heap)
        if d > dist[u]:
            continue
        if u == goal_idx:
            break
        for v, w in adj[u]:
            nd = d + w
            if nd < dist[v]:
                dist[v] = nd
                prev[v] = u
                heapq.heappush(heap, (nd, v))

    # reconstruct path
    if dist[goal_idx] == float('inf'):
        return []  # no path
    path_idx = []
    cur = goal_idx
    while cur is not None:
        path_idx.append(cur)
        cur = prev[cur]
    path_idx.reverse()
    return [pts[i] for i in path_idx]


def _plan_path():
    """Compute a safe path once and store it in the global `_path`."""
    global _path, _wp_idx
    # safety margin – we require at least 0.8 m clearance (the previous
    # experiments succeeded with >1.0 m, 0.8 m gives a bit of slack)
    margin = 0.8

    pts, adj = _build_visibility_graph(margin)
    # start is index 0, goal is index 1 (as inserted above)
    path = _dijkstra(pts, adj, 0, 1)

    if not path:
        print("DBG", f"Path planning failed: no clearance path with margin {margin}")
        _path = []  # empty – controller will just stop
    else:
        # drop the first point (it's exactly START) – we start heading to the next one
        _path = path[1:]
        _wp_idx = 0
        # Debug: report basic stats
        seg_lengths = [_euclidean(_path[i], _path[i + 1]) for i in range(len(_path) - 1)]
        min_clear = min(segment_clearance(_path[i], _path[i + 1]) for i in range(len(_path) - 1)) if _path else 0
        print("DBG", f"Planned {len(_path)} waypoints, total_len {sum(seg_lengths):.2f} m, "
                    f"min_seg_clearance {min_clear:.2f} m, first_seg {(_path[0] if _path else None)}")


# ----------------------------------------------------------------------
# Main controller
# ----------------------------------------------------------------------
def controller(t, pose, env):
    """Follow a pre‑computed clearance‑aware path while reacting to unmapped
    (dynamic) obstacles seen by the lidar sensors."""
    global _path, _wp_idx, _avoid_mode, _avoid_target

    # Initialise path on first call
    if _path is None:
        _plan_path()
        if not _path:
            # No viable path – stay still
            return 0.0, 0.0, False

    # ------------------------------------------------------------------
    # Sensor processing – find dynamic obstacles (points not belonging to the map)
    # ------------------------------------------------------------------
    # 2‑D lidar (front + back)
    pts_front = lidar2d_points("front")
    pts_back = lidar2d_points("back")
    # 3‑D lidar – keep only points in the robot’s height band (0.2‑2.0 m)
    pts3d = lidar3d_points()
    if pts3d.size:
        pts3d = pts3d[(pts3d[:, 2] >= 0.2) & (pts3d[:, 2] <= 2.0), :2]  # drop z, keep x,y

    # combine and transform to world frame
    all_pts_robot = np.vstack([pts_front, pts_back, pts3d]) if pts3d.size else np.vstack([pts_front, pts_back])
    if all_pts_robot.size:
        all_pts_world = to_world(all_pts_robot, pose)
        # keep only points that are not explained by the static map (margin 0.5 m)
        dyn_pts = unmapped_points(all_pts_world, margin=0.5)
    else:
        dyn_pts = np.zeros((0, 2))

    # ------------------------------------------------------------------
    # Decide whether we need to avoid a dynamic obstacle
    # ------------------------------------------------------------------
    avoid_radius = 0.6  # meters – if a dynamic point gets this close we deviate
    if dyn_pts.shape[0]:
        # distances to robot centre
        dists = np.hypot(dyn_pts[:, 0] - pose[0], dyn_pts[:, 1] - pose[1])
        close_idx = np.where(dists < avoid_radius)[0]
    else:
        close_idx = np.array([], dtype=int)

    if close_idx.size and not _avoid_mode:
        # Enter avoidance mode – pick the nearest point and set a temporary target
        nearest = dyn_pts[close_idx[np.argmin(dists[close_idx])]]
        # Compute a direction that steers roughly away from the obstacle.
        # We choose a point 0.8 m to the side of the robot (perpendicular to the line
        # from robot to obstacle) to get around it.
        angle_to_obs = math.atan2(nearest[1] - pose[1], nearest[0] - pose[0])
        # Choose left or right side depending on which gives larger clearance
        left_dir = _wrap_angle(angle_to_obs + math.pi / 2)
        right_dir = _wrap_angle(angle_to_obs - math.pi / 2)

        # Test both candidate points
        cand_dist = 0.8
        left_pt = (pose[0] + cand_dist * math.cos(left_dir),
                   pose[1] + cand_dist * math.sin(left_dir))
        right_pt = (pose[0] + cand_dist * math.cos(right_dir),
                    pose[1] + cand_dist * math.sin(right_dir))

        left_clear = segment_clearance(pose[:2], left_pt)
        right_clear = segment_clearance(pose[:2], right_pt)

        if left_clear > right_clear:
            _avoid_target = left_pt
        else:
            _avoid_target = right_pt

        _avoid_mode = True
        print("DBG", f"t {t:.2f} ENTER_AVOID obs_dist {dists[close_idx].min():.2f} target {_avoid_target}")

    elif _avoid_mode:
        # While in avoidance mode, check if the obstacle is gone
        if not close_idx.size:
            # No close dynamic points – exit avoidance mode
            _avoid_mode = False
            _avoid_target = None
            print("DBG", f"t {t:.2f} EXIT_AVOID")
        # else stay in avoidance mode

    # ------------------------------------------------------------------
    # Choose the current navigation target
    # ------------------------------------------------------------------
    if _avoid_mode and _avoid_target is not None:
        target = _avoid_target
        mode = "avoid"
    else:
        # Normal path‑following
        if _wp_idx >= len(_path):
            # We have reached the final waypoint – start alignment phase
            target = (GOAL[0], GOAL[1])
            mode = "align"
        else:
            target = _path[_wp_idx]
            mode = "path"

    # ------------------------------------------------------------------
    # Compute motion commands (same law as the verified “follow‑path” controller)
    # ------------------------------------------------------------------
    x, y, yaw = pose
    tx, ty = target
    dx, dy = tx - x, ty - y
    dist = math.hypot(dx, dy)
    e = _wrap_angle(math.atan2(dy, dx) - yaw)

    # waypoint progression (only when not avoiding)
    if not _avoid_mode and mode == "path" and dist < 0.35:
        _wp_idx += 1
        print("DBG", f"t {t:.2f} REACHED_WP idx {_wp_idx}")

    # Alignment at the final goal
    if mode == "align" and dist < 0.25:
        e = _wrap_angle(GOAL[2] - yaw)
        v = 0.0
        w = _clamp(1.5 * e, -0.6, 0.6)
        done = abs(e) < 0.05
        print("DBG", f"t {t:.2f} ALIGN dist {dist:.2f} e {e:.2f} v {v:.2f} w {w:.2f} done {done}")
        return v, w, done

    # Normal motion law
    if abs(e) > 0.35:
        v = 0.0
    else:
        v = min(0.6, 0.5 * dist + 0.1)

    w = _clamp(1.5 * e, -0.8, 0.8)

    # Debug output (first line of each 0.5 s window will be kept)
    print("DBG", f"t {t:.2f} pose {x:.2f},{y:.2f},{yaw:.2f} mode {mode} wp_idx {_wp_idx} "
                f"target {tx:.2f},{ty:.2f} dist {dist:.2f} e {e:.2f} v {v:.2f} w {w:.2f}")

    return v, w, False

# ========================= [END EDIT REGION] ===============================
```