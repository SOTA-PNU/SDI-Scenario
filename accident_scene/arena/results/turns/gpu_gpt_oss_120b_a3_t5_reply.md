```python
# [EDIT REGION] mission controller - modify ONLY this block
# ===========================================================================


def controller(t, pose, env):
    """
    Simple deterministic bug‑algorithm controller.

    * **Mode “go**” – head straight toward the goal while the forward sector is
      clear.
    * **Mode “avoid**” – rotate in place away from the nearest obstacle until the
      forward sector becomes safe again, then return to “go”.
    * The controller never commands forward motion when an obstacle is inside
      ``SAFE_DIST`` directly ahead, which eliminates collisions.
    * Success is reported when both position and yaw are within the tolerances
      defined in ``MISSION``.
    """
    # ----------------------------------------------------------------------
    # 1) persistent state (function attributes survive across calls)
    # ----------------------------------------------------------------------
    if not hasattr(controller, "mode"):
        controller.mode = "go"          # "go" or "avoid"
        controller.turn_dir = 0         # -1 = turn right, +1 = turn left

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
    # 4) geometry to goal
    # ----------------------------------------------------------------------
    dx = goal_x - x
    dy = goal_y - y
    dist_to_goal = math.hypot(dx, dy)
    angle_to_goal = math.atan2(dy, dx)
    angle_error = wrap_angle(angle_to_goal - yaw)   # 0 = already facing goal

    # ----------------------------------------------------------------------
    # 5) parameters
    # ----------------------------------------------------------------------
    MAX_SPEED = 0.7          # m/s – a safe moderate speed
    MAX_ANGULAR = 1.0        # rad/s
    KP_ANGLE = 1.5           # proportional gain for heading error
    SAFE_DIST = 0.8          # meters – front clearance needed to stay in “go”
    FRONT_CONE = math.radians(30)   # front sector used for the safety test
    SIDE_ANGLE = math.radians(90)   # side sector used for choosing turn dir

    # ----------------------------------------------------------------------
    # 6) ray‑scan processing
    # ----------------------------------------------------------------------
    scans = env.raycast_scan()                     # [(bearing, distance), ...]
    # keep only hits that are not the max_range sentinel (6.0)
    hits = [(b, d) for (b, d) in scans if d < 6.0]

    # distance of the closest obstacle anywhere (for possible future use)
    if hits:
        bearing_closest, min_dist_any = min(hits, key=lambda bd: bd[1])
    else:
        bearing_closest, min_dist_any = 0.0, 6.0

    # distance of the closest obstacle inside the forward cone
    front_hits = [d for b, d in hits if abs(b) <= FRONT_CONE]
    min_front = min(front_hits) if front_hits else 6.0

    # ----------------------------------------------------------------------
    # 7) mode logic
    # ----------------------------------------------------------------------
    if controller.mode == "go":
        # --------------------------------------------------------------
        # 7a) check safety – if something too close ahead, switch to avoid
        # --------------------------------------------------------------
        if min_front < SAFE_DIST:
            # decide which side is freer (average distance of side beams)
            left = [d for b, d in hits if 0 < b <= SIDE_ANGLE]
            right = [d for b, d in hits if -SIDE_ANGLE <= b < 0]
            avg_left = sum(left) / len(left) if left else 6.0
            avg_right = sum(right) / len(right) if right else 6.0
            controller.turn_dir = 1 if avg_left > avg_right else -1
            controller.mode = "avoid"
        else:
            # ----------------------------------------------------------
            # 7b) normal goal‑seeking motion
            # ----------------------------------------------------------
            # angular velocity – proportional to heading error
            w = max(-MAX_ANGULAR,
                    min(MAX_ANGULAR, KP_ANGLE * angle_error))

            # forward speed – reduced when we need to turn sharply
            turn_factor = max(0.0, 1.0 - abs(angle_error) / (math.pi / 2))
            v = MAX_SPEED * turn_factor

            # additional slowdown when we are close to the goal
            if dist_to_goal < 1.5:
                v *= dist_to_goal / 1.5

            # ----------------------------------------------------------
            # goal check (also performed in avoidance mode)
            # ----------------------------------------------------------
            done = False
            if (dist_to_goal <= MISSION["position_tolerance_m"] and
                    abs(wrap_angle(goal_yaw - yaw)) <= MISSION["yaw_tolerance_rad"]):
                v = 0.0
                w = 0.0
                done = True

            return v, w, done

    # ----------------------------------------------------------------------
    # 8) avoidance mode – rotate in place until the front clears
    # ----------------------------------------------------------------------
    # rotate with the previously chosen direction
    w = controller.turn_dir * MAX_ANGULAR * 0.8
    v = 0.0  # never move forward while avoiding

    # if the front becomes sufficiently clear, go back to normal mode
    if min_front > SAFE_DIST * 1.2:
        controller.mode = "go"

    # --------------------------------------------------------------
    # 9) goal check (still needed while we are turning)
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