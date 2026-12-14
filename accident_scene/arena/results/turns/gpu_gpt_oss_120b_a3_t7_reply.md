```python
# [EDIT REGION] mission controller - modify ONLY this block
# ===========================================================================


def controller(t, pose, env):
    """
    Deterministic reactive controller with a tiny state machine.

    * **Mode “forward**” – drive toward the goal while the forward sector is
      clear.
    * **Mode “turn**”    – rotate in place (no forward motion) until the
      forward sector becomes safe again, then resume “forward”.
    * The robot never moves forward when an obstacle is closer than
      ``SAFE_DIST`` directly ahead, which prevents collisions.
    * Success is reported when both position and yaw are inside the tolerances
      defined in ``MISSION``.
    """
    # ----------------------------------------------------------------------
    # 1) persistent state (function attributes survive across calls)
    # ----------------------------------------------------------------------
    if not hasattr(controller, "mode"):
        controller.mode = "forward"   # "forward" or "turn"
        controller.turn_dir = 0       # -1 = turn right, +1 = turn left
        controller.turn_start = 0.0   # time when we entered turn mode

    # ----------------------------------------------------------------------
    # 2) unpack pose and goal
    # ----------------------------------------------------------------------
    x, y, yaw = pose
    goal_x, goal_y, goal_yaw = GOAL

    # ----------------------------------------------------------------------
    # 3) helpers
    # ----------------------------------------------------------------------
    def wrap_angle(a):
        """Wrap angle to [-π, π]."""
        return (a + math.pi) % (2 * math.pi) - math.pi

    # ----------------------------------------------------------------------
    # 4) geometry to goal (world frame)
    # ----------------------------------------------------------------------
    dx = goal_x - x
    dy = goal_y - y
    dist_to_goal = math.hypot(dx, dy)
    angle_to_goal = math.atan2(dy, dx)
    angle_error = wrap_angle(angle_to_goal - yaw)   # 0 = already pointing at goal

    # ----------------------------------------------------------------------
    # 5) parameters (tuned for safety & speed)
    # ----------------------------------------------------------------------
    MAX_SPEED = 0.9          # m/s – fast enough to finish within 120 s
    MAX_ANGULAR = 1.0        # rad/s
    KP_ANGLE = 1.8           # proportional gain for heading error
    SAFE_DIST = 0.7          # meters – must be clear ahead to stay in forward mode
    FRONT_CONE = math.radians(30)   # front sector used for safety check
    SIDE_ANGLE = math.radians(90)   # side sector used for picking turn direction
    TURN_TIMEOUT = 8.0       # seconds – give up turning after this, flip direction

    # ----------------------------------------------------------------------
    # 6) ray‑scan processing
    # ----------------------------------------------------------------------
    scans = env.raycast_scan()                     # [(bearing, distance), ...]
    # keep only hits that are not the max_range sentinel (6.0)
    hits = [(b, d) for (b, d) in scans if d < 6.0]

    # distance of the closest obstacle inside the forward cone
    front_hits = [d for b, d in hits if abs(b) <= FRONT_CONE]
    min_front = min(front_hits) if front_hits else 6.0

    # ----------------------------------------------------------------------
    # 7) mode handling
    # ----------------------------------------------------------------------
    if controller.mode == "forward":
        # --------------------------------------------------------------
        # 7a) safety test – switch to turn mode if something too close ahead
        # --------------------------------------------------------------
        if min_front < SAFE_DIST:
            # decide which side has more clearance (average distance of side beams)
            left = [d for b, d in hits if 0 < b <= SIDE_ANGLE]
            right = [d for b, d in hits if -SIDE_ANGLE <= b < 0]
            avg_left = sum(left) / len(left) if left else 6.0
            avg_right = sum(right) / len(right) if right else 6.0
            controller.turn_dir = 1 if avg_left > avg_right else -1
            controller.mode = "turn"
            controller.turn_start = t
        else:
            # ----------------------------------------------------------
            # 7b) normal forward motion toward the goal
            # ----------------------------------------------------------
            # angular command – proportional to heading error, clipped
            w = max(-MAX_ANGULAR,
                    min(MAX_ANGULAR, KP_ANGLE * angle_error))

            # forward speed – reduced when we need to turn sharply
            turn_factor = max(0.0, 1.0 - abs(angle_error) / (math.pi / 2))
            v = MAX_SPEED * turn_factor

            # additional slowdown when we are close to the goal
            if dist_to_goal < 1.5:
                v *= dist_to_goal / 1.5

            # ----------------------------------------------------------
            # goal check (also performed in turn mode)
            # ----------------------------------------------------------
            done = False
            if (dist_to_goal <= MISSION["position_tolerance_m"] and
                    abs(wrap_angle(goal_yaw - yaw)) <= MISSION["yaw_tolerance_rad"]):
                v = 0.0
                w = 0.0
                done = True

            return v, w, done

    # ----------------------------------------------------------------------
    # 8) turn mode – rotate in place until front clears or timeout expires
    # ----------------------------------------------------------------------
    # rotate with the previously chosen direction
    w = controller.turn_dir * MAX_ANGULAR * 0.8
    v = 0.0  # never move forward while turning

    # if the front becomes sufficiently clear, go back to forward mode
    if min_front > SAFE_DIST * 1.2:
        controller.mode = "forward"
    # also abort the turn if we have been turning for a long time – flip direction
    elif t - controller.turn_start > TURN_TIMEOUT:
        controller.turn_dir *= -1
        controller.turn_start = t

    # --------------------------------------------------------------
    # 9) goal check while turning (still required)
    # --------------------------------------------------------------
    done = False
    if (dist_to_goal <= MISSION["position_tolerance_m"] and
            abs(wrap_angle(goal_yaw - yaw)) <= MISSION["yaw_tolerance_rad"]):
        v = 0.0
        w = 0.0
        done = True

    return v, w, done


# ========================= [END EDIT REGION] ===============================
```