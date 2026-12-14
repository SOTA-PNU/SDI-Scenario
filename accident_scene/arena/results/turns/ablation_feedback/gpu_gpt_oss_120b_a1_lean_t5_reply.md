```python
# [EDIT REGION] mission controller - modify ONLY this block
# ===========================================================================


def _wrap_angle(a):
    """Wrap angle to the interval [-π, π]."""
    return (a + math.pi) % (2 * math.pi) - math.pi


def controller(t, pose, env):
    """
    Bug‑type controller:
      * “go”  – drive toward the goal with a proportional heading controller.
      * “wall” – when an obstacle blocks the forward sector, follow the
                 obstacle on the side with more clearance (left‑hand rule).
    The controller keeps its state on the function object itself, so no
    external storage is required.
    """
    # ----------------------------------------------------------------------
    # Tunable parameters (chosen to be safe yet fast enough for the arena)
    # ----------------------------------------------------------------------
    MAX_SPEED = 1.2          # m/s – top forward speed in “go” mode
    WALL_SPEED = 0.6         # m/s – forward speed while wall‑following
    MAX_TURN = 1.0           # rad/s – absolute limit for angular speed
    KP_ANGLE = 2.0           # proportional gain for heading error
    KP_WALL = 1.0            # proportional gain for side‑distance error
    SAFE_FRONT = 0.8         # m – distance at which the front is considered blocked
    STOP_FRONT = 0.4         # m – stop forward motion if something is very close
    D_TARGET = 0.6           # m – desired distance to the wall while following
    SIDE_ANGLE = math.radians(60)   # consider bearings beyond this as side beams
    # ----------------------------------------------------------------------

    # ---------- initialise persistent state on first call -----------------
    if not hasattr(controller, "mode"):
        controller.mode = "go"          # "go" or "wall"
        controller.side = 1            # +1 = follow left wall, -1 = follow right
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
    scans = env.raycast_scan()                     # [(bearing, distance), ...]
    # distance == max_range (6.0) means no hit; treat it as “far”
    # Front sector: |bearing| <= 30°
    front_dist = min(
        (d for b, d in scans if abs(b) <= math.radians(30)),
        default=6.0,
    )
    # Left side sector: bearing > +SIDE_ANGLE
    left_dist = min(
        (d for b, d in scans if b > SIDE_ANGLE),
        default=6.0,
    )
    # Right side sector: bearing < -SIDE_ANGLE
    right_dist = min(
        (d for b, d in scans if b < -SIDE_ANGLE),
        default=6.0,
    )
    # ---------------------------------------------------------------------

    # ---------- compute heading to goal ------------------------------------
    target_angle = math.atan2(dy, dx)
    angle_error = _wrap_angle(target_angle - yaw)
    # ---------------------------------------------------------------------

    # ---------- state machine ---------------------------------------------
    if controller.mode == "go":
        # If something blocks the front, switch to wall‑following
        if front_dist < SAFE_FRONT:
            # Choose the side with more clearance to follow
            if left_dist > right_dist:
                controller.side = 1   # follow left wall
            else:
                controller.side = -1  # follow right wall
            controller.mode = "wall"

            # In wall mode we stop forward motion for the first step
            v = 0.0
            w = controller.side * MAX_TURN
        else:
            # Drive toward the goal
            w = max(-MAX_TURN, min(MAX_TURN, KP_ANGLE * angle_error))

            # Reduce speed when we need to turn sharply
            align_factor = max(0.0, math.cos(angle_error))

            # Slow down as we approach the goal (linear ramp)
            goal_factor = min(1.0, dist_to_goal / 5.0)

            v = MAX_SPEED * align_factor * goal_factor

            # Hard stop if something is extremely close ahead
            if front_dist < STOP_FRONT:
                v = 0.0
    else:  # controller.mode == "wall"
        # Follow the chosen side wall
        side_dist = left_dist if controller.side == 1 else right_dist

        # Error = desired distance – measured distance
        dist_error = D_TARGET - side_dist

        # Turn rate tries to keep the side distance, plus a small bias toward
        # the goal direction so we eventually make progress.
        w_wall = controller.side * KP_WALL * dist_error
        w_goal = KP_ANGLE * angle_error * 0.3   # weaker influence while wall‑following
        w = max(-MAX_TURN, min(MAX_TURN, w_wall + w_goal))

        v = WALL_SPEED

        # If the front is clear again and we are roughly aligned with the goal,
        # go back to “go” mode.
        if front_dist >= SAFE_FRONT and abs(angle_error) < 0.35:
            controller.mode = "go"

        # Safety stop if something is too close ahead
        if front_dist < STOP_FRONT:
            v = 0.0
    # ---------------------------------------------------------------------

    return v, w, False


# ========================= [END EDIT REGION] ===============================
```