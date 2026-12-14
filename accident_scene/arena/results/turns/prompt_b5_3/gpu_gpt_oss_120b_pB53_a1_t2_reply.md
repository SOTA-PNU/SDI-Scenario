```python
# [EDIT REGION] mission controller - modify ONLY this block
# ===========================================================================

def controller(t, pose, env):
    """Waypoint navigation with an initial pause to let moving objects pass.

    After 5 seconds, the robot follows a series of waypoints designed to stay
    clear of the forklifts and static obstacles:

    1. Move east to x = -6.0 (just east of Forklift_01).
    2. Move north to y = 5.0 (above the moving‑object corridor).
    3. Move east to x = 6.0 (past the second forklift).
    4. Move north to y = 12.0.
    5. Move east to x = 8.0, y = 12.0 (approach the goal from the south).
    6. Align to the final goal pose (8.0, 16.5, yaw = 1.0138).

    The controller follows the same tracking law as the specification:
    - Turn in place if the heading error |e| > 0.35 rad.
    - Otherwise drive forward with v = min(0.6, 0.5*dist + 0.1).
    - Angular velocity w = clamp(1.5*e, -0.8, 0.8).

    The final goal is reached when the robot is within 0.25 m of the goal
    and its yaw error is less than 0.05 rad; at that point the controller
    returns ``done=True``.
    """
    # ----------------------------------------------------------------------
    # 1) Initial pause – give moving objects time to clear the start area.
    if t < 5.0:
        return 0.0, 0.0, False

    # 2) One‑time waypoint initialization.
    if not hasattr(controller, "init"):
        controller.waypoints = [
            (-6.0, -10.8, 0.0),   # east past Forklift_01
            (-6.0, 5.0,   0.0),   # north above moving objects
            (6.0,  5.0,   0.0),   # east past the second forklift
            (6.0, 12.0,   0.0),   # north up the east side
            (8.0, 12.0,   0.0),   # approach goal from south
            (8.0, 16.5, 1.0138),  # final goal (position + yaw)
        ]
        controller.idx = 0
        controller.init = True

    # Helper to clamp values.
    def clamp(v, lo, hi):
        return max(lo, min(hi, v))

    # ----------------------------------------------------------------------
    # 3) Current pose.
    x, y, yaw = pose
    tx, ty, t_yaw = controller.waypoints[controller.idx]

    # 4) Vector to current waypoint.
    dx = tx - x
    dy = ty - y
    dist = math.hypot(dx, dy)
    target_ang = math.atan2(dy, dx)
    # Heading error wrapped to [-π, π].
    e = (target_ang - yaw + math.pi) % (2 * math.pi) - math.pi

    # 5) Advance to the next waypoint when close enough.
    if controller.idx < len(controller.waypoints) - 1 and dist < 0.35:
        controller.idx += 1
        tx, ty, t_yaw = controller.waypoints[controller.idx]
        dx = tx - x
        dy = ty - y
        dist = math.hypot(dx, dy)
        target_ang = math.atan2(dy, dx)
        e = (target_ang - yaw + math.pi) % (2 * math.pi) - math.pi

    # ----------------------------------------------------------------------
    # 6) Final‑goal handling (alignment).
    if controller.idx == len(controller.waypoints) - 1:
        if dist < 0.25:
            e_align = (t_yaw - yaw + math.pi) % (2 * math.pi) - math.pi
            if abs(e_align) < 0.05:
                print(f"DBG t={t:.2f} done")
                return 0.0, 0.0, True
            w = clamp(1.5 * e_align, -0.6, 0.6)
            return 0.0, w, False

    # ----------------------------------------------------------------------
    # 7) Tracking control law (as specified).
    if abs(e) > 0.35:
        v = 0.0
    else:
        v = min(0.6, 0.5 * dist + 0.1)
    w = clamp(1.5 * e, -0.8, 0.8)

    # Debug output (visible in controller_output).
    print(
        f"DBG t={t:.2f} idx={controller.idx} pos=({x:.2f},{y:.2f}) "
        f"yaw={yaw:.2f} target=({tx:.2f},{ty:.2f}) dist={dist:.2f} "
        f"e={e:.2f} v={v:.2f} w={w:.2f}"
    )
    return v, w, False

# ========================= [END EDIT REGION] ===============================
```