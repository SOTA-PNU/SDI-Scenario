```python
# [EDIT REGION] mission controller - modify ONLY this block
# ===========================================================================


def _wrap_angle(a):
    """Wrap angle to the interval [-π, π]."""
    return (a + math.pi) % (2 * math.pi) - math.pi


def controller(t, pose, env):
    """
    Simple reactive controller that
      1. heads toward the goal with a proportional turn controller,
      2. continuously monitors the 180° ray‑scan,
      3. stops or rotates away from any obstacle that gets too close.

    The controller is completely deterministic and uses only the built‑in
    ``math`` module.
    """
    # ----------------------------------------------------------------------
    # Tunable parameters (chosen conservatively to keep the robot safe)
    # ----------------------------------------------------------------------
    MAX_SPEED       = 0.6    # m/s – top forward speed
    MAX_TURN        = 1.0    # rad/s – absolute limit for yaw rate
    KP_ANGLE        = 2.0    # proportional gain for heading error
    SAFE_DIST       = 0.70   # m – front sector considered “blocked” below this
    CRITICAL_DIST   = 0.35   # m – immediate stop / rotate when closer than this
    REDUCE_FACTOR   = 0.5    # speed scaling when an obstacle is inside SAFE_DIST
    FRONT_ANGLE     = math.radians(30)   # half‑width of the forward sector
    # ----------------------------------------------------------------------

    # ------------ persistent state (first call) ---------------------------
    if not hasattr(controller, "mode"):
        controller.mode = "GO"      # "GO" or "ROTATE"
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

    # ---------- sensor processing -----------------------------------------
    scans = env.raycast_scan()                 # [(bearing, distance), ...]
    # Find the closest obstacle in the *forward* sector (|bearing| ≤ FRONT_ANGLE)
    min_front_dist = 6.0
    min_front_bearing = 0.0
    for bearing, dist in scans:
        if abs(bearing) <= FRONT_ANGLE and dist < min_front_dist:
            min_front_dist = dist
            min_front_bearing = bearing
    # ---------------------------------------------------------------------

    # ---------- state machine ---------------------------------------------
    if controller.mode == "GO":
        # If something is dangerously close, switch to ROTATE mode
        if min_front_dist < CRITICAL_DIST:
            controller.mode = "ROTATE"
            # Turn away from the obstacle (opposite sign of its bearing)
            turn_dir = -1 if min_front_bearing > 0 else 1
            v = 0.0
            w = turn_dir * MAX_TURN
        else:
            # ---------- go‑to‑goal part ----------
            target_angle = math.atan2(dy, dx)
            angle_error = _wrap_angle(target_angle - yaw)

            # Proportional turn toward the goal
            w_goal = KP_ANGLE * angle_error

            # If an obstacle is inside the safe distance, add a small
            # repulsive turn away from it.
            w_avoid = 0.0
            if min_front_dist < SAFE_DIST:
                # The closer the obstacle, the stronger the repulsive turn.
                rep_strength = (SAFE_DIST - min_front_dist) / SAFE_DIST
                w_avoid = -math.copysign(MAX_TURN * rep_strength, min_front_bearing)

            w = w_goal + w_avoid
            # Clamp turn rate
            w = max(-MAX_TURN, min(MAX_TURN, w))

            # Forward speed:
            #   - reduce when we need to turn sharply (cosine factor)
            #   - reduce when an obstacle is inside SAFE_DIST
            align_factor = max(0.0, math.cos(angle_error))
            speed_factor = align_factor
            if min_front_dist < SAFE_DIST:
                speed_factor *= REDUCE_FACTOR * (min_front_dist / SAFE_DIST)

            # Slow down when we are close to the goal (linear ramp)
            goal_factor = min(1.0, dist_to_goal / 5.0)

            v = MAX_SPEED * speed_factor * goal_factor
    else:   # ROTATE mode
        # Keep rotating away from the closest front obstacle
        turn_dir = -1 if min_front_bearing > 0 else 1
        v = 0.0
        w = turn_dir * MAX_TURN

        # Exit ROTATE mode once the forward sector is clear enough
        if min_front_dist >= SAFE_DIST:
            controller.mode = "GO"
    # ---------------------------------------------------------------------

    return v, w, False


# ========================= [END EDIT REGION] ===============================
```