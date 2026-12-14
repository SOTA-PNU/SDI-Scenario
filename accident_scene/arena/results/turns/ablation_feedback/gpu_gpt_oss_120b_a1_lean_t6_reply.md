```python
# [EDIT REGION] mission controller - modify ONLY this block
# ===========================================================================


def _wrap_angle(a):
    """Wrap angle to the interval [-π, π]."""
    return (a + math.pi) % (2 * math.pi) - math.pi


def controller(t, pose, env):
    """
    Deterministic state‑machine controller:

    * **FORWARD** – drive toward the goal with a proportional heading controller.
      Forward speed is reduced when the robot is not pointing toward the goal
      and when an obstacle is detected in the forward sector.

    * **ROTATE** – when an obstacle gets too close in front, stop and rotate
      in place away from the closest obstacle until the forward sector is clear,
      then return to FORWARD.

    No randomness, no external imports – only the built‑in ``math`` module.
    """
    # ----------------------------------------------------------------------
    # Tunable parameters (kept modest to stay safe in the cluttered arena)
    # ----------------------------------------------------------------------
    MAX_SPEED      = 1.2   # m/s – top forward speed
    MAX_TURN       = 1.0   # rad/s – top angular speed
    KP_ANGLE       = 2.0   # proportional gain for heading error
    FRONT_ANGLE    = math.radians(30)   # half‑width of the forward sector
    CRITICAL_DIST  = 0.45  # m – distance that forces an immediate rotate
    SAFE_DIST      = 0.80  # m – distance at which the forward sector is considered clear
    REDUCE_DIST    = 1.0   # m – start scaling speed when an obstacle is within this range
    # ----------------------------------------------------------------------

    # ------------ persistent state (first call) ---------------------------
    if not hasattr(controller, "mode"):
        controller.mode = "FORWARD"   # or "ROTATE"
    # ---------------------------------------------------------------------

    x, y, yaw = pose
    goal_x, goal_y, goal_yaw = GOAL

    # ---------- termination test -----------------------------------------
    dx = goal_x - x
    dy = goal_y - y
    dist_to_goal = math.hypot(dx, dy)
    if (dist_to_goal <= MISSION["position_tolerance_m"] and
            abs(_wrap_angle(goal_yaw - yaw)) <= MISSION["yaw_tolerance_rad"]):
        return 0.0, 0.0, True
    # ---------------------------------------------------------------------

    # ---------- sensor scan ------------------------------------------------
    scans = env.raycast_scan()               # [(bearing, distance), ...]
    # distance == max_range (6.0) means “no hit”
    # Find the closest obstacle in the forward sector
    front_dist = 6.0
    front_bearing = 0.0
    for bearing, dist in scans:
        if abs(bearing) <= FRONT_ANGLE and dist < front_dist:
            front_dist = dist
            front_bearing = bearing
    # ---------------------------------------------------------------------

    # ---------- state machine -----------------------------------------------
    if controller.mode == "FORWARD":
        # If something is dangerously close, switch to ROTATE
        if front_dist < CRITICAL_DIST:
            controller.mode = "ROTATE"
            # Decide turn direction: opposite sign of the bearing of the closest front obstacle
            turn_dir = -1 if front_bearing > 0 else 1   # turn away
            v = 0.0
            w = turn_dir * MAX_TURN
        else:
            # Drive toward the goal
            target_angle = math.atan2(dy, dx)
            angle_error = _wrap_angle(target_angle - yaw)

            # Proportional turn
            w = max(-MAX_TURN, min(MAX_TURN, KP_ANGLE * angle_error))

            # Base forward speed (scaled by alignment)
            align_factor = max(0.0, math.cos(angle_error))

            # Slow down when we are near the goal (linear ramp)
            goal_factor = min(1.0, dist_to_goal / 5.0)

            # Reduce speed if an obstacle is in front but not yet critical
            if front_dist < REDUCE_DIST:
                obstacle_factor = front_dist / REDUCE_DIST   # 0..1
            else:
                obstacle_factor = 1.0

            v = MAX_SPEED * align_factor * goal_factor * obstacle_factor
    else:   # ROTATE mode
        # Keep rotating away from the closest front obstacle
        turn_dir = -1 if front_bearing > 0 else 1
        v = 0.0
        w = turn_dir * MAX_TURN

        # Exit rotate mode when the forward sector becomes safe
        if front_dist >= SAFE_DIST:
            controller.mode = "FORWARD"
    # ---------------------------------------------------------------------

    return v, w, False


# ========================= [END EDIT REGION] ===============================
```