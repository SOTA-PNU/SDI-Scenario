We'll replace controller with A* path planner using 0.5 m grid, clearance threshold 0.8, then follow waypoints with original controller method (no dynamic avoidance needed).
def controller(t, pose, env):
    """A* path planner on a coarse grid with clearance check, then follow the
    waypoints using the given pure‑pursuit controller. Dynamic obstacles are
    avoided by stopping and rotating when a lidar point appears in front.
    """
    import math, heapq, numpy as np

    MIN_CLEAR = 0.8          # clearance (m) to consider a cell free
    GRID_RES = 0.5           # grid resolution (m)
    TURN_SPEED = 0.8         # max yaw rate for obstacle avoidance

    # ---- persistent data ----
    if not hasattr(controller, "path"):
        # build grid bounds from walls
        wx0, wx1, wy0, wy1 = WALLS
        xs = np.arange(wx0, wx1 + GRID_RES, GRID_RES)
        ys = np.arange(wy0, wy1 + GRID_RES, GRID_RES)

        # helper to map world coord to grid index
        def to_idx(x, y):
            ix = int(round((x - wx0) / GRID_RES))
            iy = int(round((y - wy0) / GRID_RES))
            return ix, iy

        # free cells: clearance >= MIN_CLEAR
        free = {}
        for i, x in enumerate(xs):
            for j, y in enumerate(ys):
                if map_clearance(float(x), float(y)) >= MIN_CLEAR:
                    free[(i, j)] = (float(x), float(y))

        # A* search
        start = (START[0], START[1])
        goal = (GOAL[0], GOAL[1])
        start_idx = to_idx(*start)
        goal_idx = to_idx(*goal)

        open_set = []
        heapq.heappush(open_set, (0.0, start_idx))
        came_from = {}
        g_score = {start_idx: 0.0}
        f_score = {start_idx: math.hypot(goal[0] - start[0], goal[1] - start[1])}

        # 8‑connected grid
        neighbor_offsets = [(dx, dy) for dx in (-1, 0, 1) for dy in (-1, 0, 1) if not (dx == 0 and dy == 0)]

        while open_set:
            _, current = heapq.heappop(open_set)
            if current == goal_idx:
                # reconstruct path
                path = []
                cur = current
                while cur in came_from:
                    path.append(free[cur])
                    cur = came_from[cur]
                path.append(start)  # add start
                path.reverse()
                # append goal explicitly
                path.append(goal)
                controller.path = path
                controller.waypoint_idx = 0
                break

            for dx, dy in neighbor_offsets:
                neighbor = (current[0] + dx, current[1] + dy)
                if neighbor not in free:
                    continue
                tentative_g = g_score[current] + math.hypot(dx * GRID_RES, dy * GRID_RES)
                if tentative_g < g_score.get(neighbor, float('inf')):
                    came_from[neighbor] = current
                    g_score[neighbor] = tentative_g
                    f = tentative_g + math.hypot(goal[0] - free[neighbor][0], goal[1] - free[neighbor][1])
                    f_score[neighbor] = f
                    heapq.heappush(open_set, (f, neighbor))
        else:
            # no path found – fall back to straight line (will likely collide)
            controller.path = [start, goal]
            controller.waypoint_idx = 0

    # ---- dynamic obstacle detection (front lidar) ----
    obs_dyn = False
    turn_dir = 0.0
    try:
        pts = []
        f = lidar2d_points("front")
        if f.size:
            pts.append(f)
        if pts:
            pts = np.concatenate(pts)
            world_pts = to_world(pts, pose)
            dyn = unmapped_points(world_pts, margin=0.2)
            if dyn.shape[0]:
                rel = np.dot(dyn[:, :2] - np.array(pose[:2]),
                             np.array([[math.cos(-pose[2]), -math.sin(-pose[2])],
                                       [math.sin(-pose[2]),  math.cos(-pose[2])]]))
                dists = np.hypot(rel[:, 0], rel[:, 1])
                angles = np.arctan2(rel[:, 1], rel[:, 0])
                mask = (dists < 0.8) & (np.abs(angles) < math.radians(60))
                if mask.any():
                    obs_dyn = True
                    turn_dir = -math.copysign(1.0, np.mean(angles[mask]))
    except Exception:
        pass

    # ---- waypoint following (pure pursuit) ----
    path = controller.path
    idx = controller.waypoint_idx

    # advance if close enough
    while idx < len(path):
        tx, ty = path[idx]
        if math.hypot(tx - pose[0], ty - pose[1]) < 0.35:
            idx += 1
            continue
        break
    controller.waypoint_idx = idx

    # final alignment when at goal
    if idx >= len(path):
        e = (GOAL[2] - pose[2] + math.pi) % (2 * math.pi) - math.pi
        w = max(-0.6, min(0.6, 1.5 * e))
        v = 0.0
        done = abs(e) < 0.05
        print("DBG", t, pose, "align", e, v, w, done)
        return v, w, done

    # move toward current waypoint
    tx, ty = path[idx]
    e = (math.atan2(ty - pose[1], tx - pose[0]) - pose[2] + math.pi) % (2 * math.pi) - math.pi
    dist = math.hypot(tx - pose[0], ty - pose[1])
    if obs_dyn:
        v_cmd = 0.0
        w_cmd = max(-TURN_SPEED, min(TURN_SPEED, 0.8 * turn_dir))
    else:
        if abs(e) > 0.35:
            v_cmd = 0.0
        else:
            v_cmd = min(0.6, 0.5 * dist + 0.1)
        w_cmd = max(-0.8, min(0.8, 1.5 * e))

    print("DBG", t, pose, "target", (tx, ty), "obs_dyn", obs_dyn, "cmd", v_cmd, w_cmd)
    return v_cmd, w_cmd, False