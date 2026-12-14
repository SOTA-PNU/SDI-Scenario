```python
# [EDIT REGION] mission controller - modify ONLY this block
# ===========================================================================


def controller(t, pose, env):
    """
    Deterministic bug‑style controller.

    Three modes are used:

    * **TURN_TO_GOAL** – rotate in place until the robot faces the goal within
      a small angular tolerance.
    * **FORWARD**       – drive forward while keeping a modest speed; if an
      obstacle appears inside the front safety cone the controller switches to
      **AVOID**.
    * **AVOID**         – rotate in place toward the side that offers the larger
      clearance until the front cone becomes clear again, then return to
      **TURN_TO_GOAL**.

    The controller stops (done=True) when both position and yaw are inside the
    tolerances defined in ``MISSION``.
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
    # persistent state (function attribute survives across calls)
    # ----------------------------------------------------------------------
    if not hasattr(controller, "mode"):
        controller.mode = "TURN_TO_GOAL"   # initial mode
        controller.turn_dir = 1.0          # +1 → left, -1 → right (used in AVOID)

    # ----------------------------------------------------------------------
    # geometric quantities (always needed for termination)
    # ----------------------------------------------------------------------
    dx = goal_x - x
    dy = goal_y - y
    distance_to_goal = math.hypot(dx, dy)
    angle_to_goal = math.atan2(dy, dx)
    heading_error = wrap(angle_to_goal - yaw)          # error in world frame

    # ----------------------------------------------------------------------
    # parameters
    # ----------------------------------------------------------------------
    MAX_SPEED = 0.6            # m/s – conservative to reduce collision risk
    MAX_ANG = 1.0              # rad/s
    KP_ANGLE = 2.0             # proportional gain for heading error
    GOAL_ANGLE_TOL = 0.1       # rad – when we consider ourselves facing the goal
    SAFETY_DIST = 0.8          # m – front obstacle distance that triggers AVOID
    CLOSE_DIST = 0.4           # m – stop forward motion when this close
    FRONT_CONE = math.radians(45)  # ±45° front cone for obstacle checking
    SLOW_GOAL_DIST = 1.0       # m – start slowing when this close to goal

    # ----------------------------------------------------------------------
    # sensor processing
    # ----------------------------------------------------------------------
    scans = env.raycast_scan()                # [(bearing, distance), ...]
    # distance of the closest obstacle inside the front cone
    front_dist = min(
        (d for b, d in scans if abs(b) <= FRONT_CONE and d < 6.0),
        default=6.0,
    )
    # average distances on left and right halves (used to decide turn direction)
    left = [d for b, d in scans if b > 0 and d < 6.0]
    right = [d for b, d in scans if b < 0 and d < 6.0]
    avg_left = sum(left) / len(left) if left else 6.0
    avg_right = sum(right) / len(right) if right else 6.0

    # ----------------------------------------------------------------------
    # mode logic
    # ----------------------------------------------------------------------
    if controller.mode == "TURN_TO_GOAL":
        # If we are already roughly facing the goal, go forward
        if abs(heading_error) <= GOAL_ANGLE_TOL:
            controller.mode = "FORWARD"
        else:
            # stay in TURN_TO_GOAL – will rotate below
            pass

    elif controller.mode == "FORWARD":
        # If something gets too close in front, switch to avoidance
        if front_dist < SAFETY_DIST:
            # decide which side is clearer and remember it
            controller.turn_dir = 1.0 if avg_left > avg_right else -1.0
            controller.mode = "AVOID"

    elif controller.mode == "AVOID":
        # When the front clears, go back to turning toward the goal
        if front_dist >= SAFETY_DIST:
            controller.mode = "TURN_TO_GOAL"

    # ----------------------------------------------------------------------
    # command generation based on current mode
    # ----------------------------------------------------------------------
    v, w = 0.0, 0.0

    if controller.mode == "TURN_TO_GOAL":
        # Rotate in place toward the goal
        w = max(-MAX_ANG, min(MAX_ANG, KP_ANGLE * heading_error))
        v = 0.0

    elif controller.mode == "FORWARD":
        # Angular correction while moving forward
        w = max(-MAX_ANG, min(MAX_ANG, KP_ANGLE * heading_error))

        # Base forward speed reduced when we need to turn sharply
        align_factor = max(0.0, 1.0 - abs(heading_error) / (math.pi / 2))
        v = MAX_SPEED * align_factor

        # Slow down near the goal
        if distance_to_goal < SLOW_GOAL_DIST:
            v *= distance_to_goal / SLOW_GOAL_DIST

        # If an obstacle is very close, stop forward motion (but keep turning)
        if front_dist < CLOSE_DIST:
            v = 0.0

    elif controller.mode == "AVOID":
        # Rotate in place toward the side with larger clearance
        w = controller.turn_dir * MAX_ANG
        v = 0.0

    # ----------------------------------------------------------------------
    # termination condition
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