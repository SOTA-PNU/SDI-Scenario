```python
# [EDIT REGION] mission controller - modify ONLY this block
# ===========================================================================


def _wrap_angle(a):
    """Wrap angle to [-π, π]."""
    return (a + math.pi) % (2 * math.pi) - math.pi


def controller(t, pose, env):
    """
    Simple state‑machine controller:
      * “go”  – drive toward the goal using a proportional heading controller.
      * “avoid” – rotate in place away from the nearest obstacle until the
                  forward sector is clear, then return to “go”.

    Only the built‑in `math` module is used and the controller keeps its
    internal state on the function object itself, so no external storage is
    required.
    """
    # ----------------------------------------------------------------------
    # Tunable parameters (all chosen to be safe and fast enough for the arena)
    # ----------------------------------------------------------------------
    MAX_SPEED = 1.2          # m/s – top forward speed
    MAX_TURN = 1.0           # rad/s – top angular speed
    KP_ANGLE = 2.0           # proportional gain for heading error
    SAFE_DIST = 0.8          # m – distance at which we consider the front blocked
    FRONT_ANGLE = math.radians(30)   # forward cone half‑width for blockage test
    # ----------------------------------------------------------------------

    # ---- initialise persistent state on first call -----------------------
    if not hasattr(controller, "mode"):
        controller.mode = "go"          # "go" or "avoid"
        controller.turn_dir = 0        # +1 = turn left, -1 = turn right
    # ---------------------------------------------------------------------

    x, y, yaw = pose
    goal_x, goal_y, goal_yaw = GOAL

    # ----- termination test ------------------------------------------------
    dx = goal_x - x
    dy = goal_y - y
    dist_to_goal = math.hypot(dx, dy)
    if (dist_to_goal <= MISSION["position_tolerance_m"] and
            abs(_wrap_angle(goal_yaw - yaw)) <= MISSION["yaw_tolerance_rad"]):
        return 0.0, 0.0, True
    # ---------------------------------------------------------------------

    # ----- sensor processing ------------------------------------------------
    scans = env.raycast_scan()                 # [(bearing, distance), ...]
    # distance == max_range (6.0) means no hit
    front_distances = [d for b, d in scans if abs(b) <= FRONT_ANGLE]
    min_front = min(front_distances) if front_distances else 6.0
    # ---------------------------------------------------------------------

    # ----- state machine ----------------------------------------------------
    if controller.mode == "go":
        # If something is too close ahead, switch to avoidance
        if min_front < SAFE_DIST:
            # Decide which side has more clearance (simple heuristic)
            left = [d for b, d in scans if b > 0]   # positive bearing = left side
            right = [d for b, d in scans if b < 0]  # negative bearing = right side
            avg_left = sum(left) / len(left) if left else 6.0
            avg_right = sum(right) / len(right) if right else 6.0
            controller.turn_dir = 1 if avg_left > avg_right else -1
            controller.mode = "avoid"
            v = 0.0
            w = controller.turn_dir * MAX_TURN
        else:
            # Drive toward the goal
            target_angle = math.atan2(dy, dx)
            angle_error = _wrap_angle(target_angle - yaw)

            # Proportional turn
            w = max(-MAX_TURN, min(MAX_TURN, KP_ANGLE * angle_error))

            # Forward speed reduced when we are not pointing toward the goal
            speed_factor = max(0.0, math.cos(angle_error))
            # Slow down when we are close to the goal (linear ramp)
            speed_factor *= min(1.0, dist_to_goal / 5.0)

            v = MAX_SPEED * speed_factor
    else:   # controller.mode == "avoid"
        # Keep rotating until the forward sector is clear again
        v = 0.0
        w = controller.turn_dir * MAX_TURN
        if min_front >= SAFE_DIST:
            controller.mode = "go"
    # ---------------------------------------------------------------------

    return v, w, False


# ========================= [END EDIT REGION] ===============================
```