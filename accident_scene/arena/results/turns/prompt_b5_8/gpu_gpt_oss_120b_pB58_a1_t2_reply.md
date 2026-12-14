```python
def controller(t, pose, env):
    """Safe perimeter navigation with dynamic‑obstacle waiting.

    1️⃣  Stay still for the first 30 s so the moving arena object clears the
        start region.
    2️⃣  Compute (once) a three‑segment “wall‑hugging” path that stays at
        least 0.8 m away from any static map object.  If any segment fails the
        clearance test we fall back to the A* planner (same as before).
    3️⃣  Follow the path using the proven “follow” controller logic.
    4️⃣  If a dynamic (unmapped) point is detected within 1.0 m we stop and
        wait (2 s) before trying again – this avoids collisions with the
        moving arena object that periodically crosses the robot’s way.
    """
    # ------------------------------------------------------------------
    # safety / NaN handling
    # ------------------------------------------------------------------
    if any(math.isnan(v) for v in pose):
        return 0.0, 0.0, True

    # ------------------------------------------------------------------
    # 1️⃣  Initial waiting period (let the mover go far away)
    # ------------------------------------------------------------------
    if t < 30.0:
        return 0.0, 0.0, False

    # ------------------------------------------------------------------
    # 2️⃣  One‑time static path creation
    # ------------------------------------------------------------------
    if not hasattr(controller, "initialized"):
        controller.initialized = True
        controller.path = []          # list of (x, y) waypoints
        controller.way_idx = 0
        controller.last_pose = pose
        controller.stuck_start = t
        controller.replan_cooldown = 0.0
        controller.wait_until = 0.0   # timestamp until which we wait

        # ---- try a simple three‑segment perimeter path -----------------
        margin = 0.8                                 # required clearance [m]
        west_x = WALLS[0] + margin                   # a point near the left wall
        start_xy = (START[0], START[1])
        inter1 = (west_x, START[1])                  # go west a bit
        inter2 = (west_x, GOAL[1])                   # then north along wall
        goal_xy = (GOAL[0], GOAL[1])

        # verify clearance for each straight segment
        if (segment_clearance(start_xy, inter1) >= margin and
                segment_clearance(inter1, inter2) >= margin and
                segment_clearance(inter2, goal_xy) >= margin):
            controller.path = [inter1, inter2, goal_xy]
            print(f"DBG using perimeter path len {len(controller.path)}")
        else:
            # fallback to A* (clearance 0.8 m)
            _plan_path(pose)

    # ------------------------------------------------------------------
    # 3️⃣  Stuck detection – re‑plan if we haven’t moved for a while
    # ------------------------------------------------------------------
    moved = math.hypot(pose[0] - controller.last_pose[0],
                       pose[1] - controller.last_pose[1])
    if moved < 0.05:
        if t - controller.stuck_start > 2.0 and t > controller.replan_cooldown:
            _plan_path(pose)
            controller.way_idx = 0
            controller.stuck_start = t
            controller.replan_cooldown = t + 5.0
    else:
        controller.stuck_start = t
    controller.last_pose = pose

    # ------------------------------------------------------------------
    # 4️⃣  Sensor reading – only the unmapped (dynamic) points matter
    # ------------------------------------------------------------------
    pts_front = lidar2d_points("front")
    pts_back = lidar2d_points("back")
    if pts_front.size and pts_back.size:
        pts = np.vstack([pts_front, pts_back])
    else:
        pts = pts_front if pts_front.size else pts_back

    if pts.size:
        pts_world = to_world(pts, pose)
        dyn_pts = unmapped_points(pts_world, margin=0.2)
    else:
        dyn_pts = np.zeros((0, 2))

    # ------------------------------------------------------------------
    # 5️⃣  Dynamic‑obstacle waiting
    # ------------------------------------------------------------------
    wait_radius = 1.0            # stop if anything this close
    if dyn_pts.shape[0]:
        dists = np.linalg.norm(dyn_pts - np.array([pose[0], pose[1]]), axis=1)
        if dists.min() < wait_radius:
            # set a future time to resume (2 s from now)
            controller.wait_until = max(controller.wait_until, t + 2.0)
    if t < controller.wait_until:
        print(f"DBG waiting t {t:.2f} until {controller.wait_until:.2f}")
        return 0.0, 0.0, False

    # ------------------------------------------------------------------
    # 6️⃣  Follow the static path (with a tiny repulsive correction)
    # ------------------------------------------------------------------
    if not controller.path:                     # safety – nothing to follow
        return 0.0, 0.0, True

    wp = controller.path[controller.way_idx]
    dx, dy = wp[0] - pose[0], wp[1] - pose[1]
    dist = math.hypot(dx, dy)

    # advance waypoint when we are close enough (except for final goal)
    if controller.way_idx < len(controller.path) - 1 and dist < 0.35:
        controller.way_idx += 1
        wp = controller.path[controller.way_idx]
        dx, dy = wp[0] - pose[0], wp[1] - pose[1]
        dist = math.hypot(dx, dy)

    # tiny repulsion from dynamic points (helps to steer around them)
    rep = np.zeros(2)
    if dyn_pts.shape[0]:
        vecs = dyn_pts - np.array([pose[0], pose[1]])
        dists = np.linalg.norm(vecs, axis=1)
        close = dists < 1.2
        if close.any():
            inv = (1.0 / dists[close] - 1.0 / 1.2)[:, None]
            rep = np.sum(inv * (vecs[close] / dists[close][:, None]), axis=0)

    des = np.array([dx, dy])
    if np.linalg.norm(des) > 1e-6:
        des = des / np.linalg.norm(des)

    combined = des + rep * 0.5
    if np.linalg.norm(combined) < 1e-6:
        combined = des
    target_angle = math.atan2(combined[1], combined[0])
    e = wrap(target_angle - pose[2])

    # ------------------------------------------------------------------
    # 7️⃣  Goal alignment (same as the verified “follow” controller)
    # ------------------------------------------------------------------
    if controller.way_idx == len(controller.path) - 1:
        goal_yaw = GOAL[2]
        if dist < 0.25:
            e_align = wrap(goal_yaw - pose[2])
            if abs(e_align) < 0.05:
                print("DBG reached_goal")
                return 0.0, 0.0, True
            w = clamp(1.5 * e_align, -0.6, 0.6)
            print(f"DBG aligning dist {dist:.2f} e {e_align:.2f} w {w:.2f}")
            return 0.0, w, False

    # ------------------------------------------------------------------
    # 8️⃣  Speed / turn‑rate control (identical to the proven controller)
    # ------------------------------------------------------------------
    if abs(e) > 0.35:
        v = 0.0
    else:
        v = min(0.6, 0.5 * dist + 0.1)
    w = clamp(1.5 * e, -0.8, 0.8)

    print(f"DBG t {t:.2f} pose {pose[0]:.2f},{pose[1]:.2f},{pose[2]:.2f} "
          f"wp_idx {controller.way_idx} dist {dist:.2f} e {e:.2f} v {v:.2f} w {w:.2f}")
    return v, w, False


def _plan_path(start_pose):
    """Fallback A* planner (clearance 0.8 m, 0.2 m grid)."""
    clearance_req = 0.8
    res = 0.2
    wx0, wx1, wy0, wy1 = WALLS
    min_x = wx0 + clearance_req
    max_x = wx1 - clearance_req
    min_y = wy0 + clearance_req
    max_y = wy1 - clearance_req

    def to_idx(x, y):
        return int((x - min_x) / res), int((y - min_y) / res)

    def to_world_idx(ix, iy):
        return min_x + ix * res + res / 2.0, min_y + iy * res + res / 2.0

    sx, sy = start_pose[0], start_pose[1]
    gx, gy = GOAL[0], GOAL[1]
    s_ix, s_iy = to_idx(sx, sy)
    g_ix, g_iy = to_idx(gx, gy)

    nx = int((max_x - min_x) / res) + 1
    ny = int((max_y - min_y) / res) + 1
    traversable = [[False] * ny for _ in range(nx)]

    for ix in range(nx):
        for iy in range(ny):
            wx, wy = to_world_idx(ix, iy)
            if map_clearance(wx, wy) >= clearance_req:
                traversable[ix][iy] = True

    open_set = []
    heapq.heappush(open_set, (0.0, (s_ix, s_iy)))
    came_from = {}
    g_score = {(s_ix, s_iy): 0.0}

    def heuristic(ix, iy):
        return math.hypot((ix - g_ix) * res, (iy - g_iy) * res)

    while open_set:
        _, current = heapq.heappop(open_set)
        if current == (g_ix, g_iy):
            break
        cx, cy = current
        for dx, dy in [(1, 0), (-1, 0), (0, 1), (0, -1),
                       (1, 1), (1, -1), (-1, 1), (-1, -1)]:
            nx_i, ny_i = cx + dx, cy + dy
            if 0 <= nx_i < nx and 0 <= ny_i < ny and traversable[nx_i][ny_i]:
                p = to_world_idx(cx, cy)
                q = to_world_idx(nx_i, ny_i)
                if segment_clearance(p, q) < clearance_req:
                    continue
                tentative_g = g_score[current] + math.hypot(dx * res, dy * res)
                if (nx_i, ny_i) not in g_score or tentative_g < g_score[(nx_i, ny_i)]:
                    g_score[(nx_i, ny_i)] = tentative_g
                    f = tentative_g + heuristic(nx_i, ny_i)
                    heapq.heappush(open_set, (f, (nx_i, ny_i)))
                    came_from[(nx_i, ny_i)] = current

    # reconstruct
    path_cells = []
    cur = (g_ix, g_iy)
    if cur in came_from or cur == (s_ix, s_iy):
        while cur != (s_ix, s_iy):
            path_cells.append(cur)
            cur = came_from.get(cur, (s_ix, s_iy))
        path_cells.append((s_ix, s_iy))
        path_cells.reverse()
        controller.path = [to_world_idx(ix, iy) for ix, iy in path_cells]
        if controller.path:
            min_seg = min(
                segment_clearance(controller.path[i], controller.path[i + 1])
                for i in range(len(controller.path) - 1)
            )
            print(f"DBG replanned_path_len {len(controller.path)} min_seg {round(min_seg,3)}")
        else:
            print("DBG replanned_no_path")
    else:
        controller.path = []
        print("DBG replanned_failed")


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


def clamp(v, lo, hi):
    return max(lo, min(hi, v))
```