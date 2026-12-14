```python
# [EDIT REGION] mission controller - modify ONLY this block
# ===========================================================================


def controller(t, pose, env):
    """
    Deterministic state‑machine controller.

    Modes
    -----
    * **GO**   – drive toward the goal while steering to stay aligned.
    * **AVOID** – an obstacle is detected within a safety distance in front.
      The robot rotates in place toward the side with larger clearance until
      the front becomes clear again, then switches back to **GO**.

    The controller stops (done=True) when the robot is inside the position and
    yaw tolerances defined in ``MISSION``.
    """
    # ----------------------------------------------------------------------
    # unpack pose and goal
    # ----------------------------------------------------------------------
    x, y, yaw = pose
    goal_x, goal_y, goal_yaw = GOAL

    # ----------------------------------------------------------------------
    # helpers
    # ----------------------------------------------------------------------
    def wrap(a):
        """Wrap angle to [-π, π]."""
        return (a + math.pi) % (2 * math.pi) - math.pi

    # ----------------------------------------------------------------------
    # persistent state (function attribute – survives across calls)
    # ----------------------------------------------------------------------
    if not hasattr(controller, "mode"):
        controller.mode = "GO"          # "GO" or "AVOID"
        controller.turn_dir = 1.0       # +1 → turn left, -1 → turn right

    # ----------------------------------------------------------------------
    # geometric data (always needed for termination)
    # ----------------------------------------------------------------------
    dx = goal_x - x
    dy = goal_y - y
    distance_to_goal = math.hypot(dx, dy)
    angle_to_goal = math.atan2(dy, dx)
    angle_error = wrap(angle_to_goal - yaw)          # error in world frame

    # ----------------------------------------------------------------------
    # parameters
    # ----------------------------------------------------------------------
    MAX_SPEED = 1.0            # m/s
    MAX_ANG = 1.0              # rad/s
    KP_ANGLE = 2.0             # proportional gain for heading error
    SAFETY_DIST = 0.9          # m – front obstacle distance that triggers avoidance
    CLOSE_DIST = 0.4           # m – stop forward motion when this close
    GOAL_SLOW = 1.0            # m – start slowing when nearer than this
    TURN_RATE = 0.8            # rad/s – rotation speed in AVOID mode

    # ----------------------------------------------------------------------
    # sensor processing
    # ----------------------------------------------------------------------
    scans = env.raycast_scan()                # [(bearing, distance), ...]
    FRONT_ANGLE = math.radians(30)            # ±30° front cone

    # distance of the closest obstacle inside the front cone
    front_dist = min(
        (d for b, d in scans if abs(b) <= FRONT_ANGLE and d < 6.0),
        default=6.0,
    )

    # average distances on left and right halves (for deciding turn direction)
    left_dists = [d for b, d in scans if b > 0 and d < 6.0]
    right_dists = [d for b, d in scans if b < 0 and d < 6.0]
    avg_left = sum(left_dists) / len(left_dists) if left_dists else 6.0
    avg_right = sum(right_dists) / len(right_dists) if right_dists else 6.0

    # ----------------------------------------------------------------------
    # mode switching
    # ----------------------------------------------------------------------
    if controller.mode == "GO":
        if front_dist < SAFETY_DIST:
            # Choose the side with larger average clearance
            controller.turn_dir = 1.0 if avg_left > avg_right else -1.0
            controller.mode = "AVOID"
    else:  # AVOID mode
        if front_dist >= SAFETY_DIST:
            controller.mode = "GO"

    # ----------------------------------------------------------------------
    # motion command generation
    # ----------------------------------------------------------------------
    if controller.mode == "AVOID":
        # Rotate in place toward the clearer side, no forward motion
        v = 0.0
        w = controller.turn_dir * TURN_RATE
    else:  # GO mode
        # Angular command (P‑controller, clamped)
        w = max(-MAX_ANG, min(MAX_ANG, KP_ANGLE * angle_error))

        # Forward speed scales with alignment and distance to goal
        align_factor = max(0.0, 1.0 - abs(angle_error) / (math.pi / 2))
        v = MAX_SPEED * align_factor

        # Slow down when we are near the goal
        if distance_to_goal < GOAL_SLOW:
            v *= distance_to_goal / GOAL_SLOW

        # Stop forward motion if an obstacle is very close
        if front_dist < CLOSE_DIST:
            v = 0.0

    # ----------------------------------------------------------------------
    # termination test
    # ----------------------------------------------------------------------
    done = False
    if (distance_to_goal <= MISSION["position_tolerance_m"] and
            abs(wrap(yaw - goal_yaw)) <= MISSION["yaw_tolerance_rad"]):
        v = 0.0
        w = 0.0
        done = True

    return v, w, done


# ========================= [END EDIT REGION] ===============================
```