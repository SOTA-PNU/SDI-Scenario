```python
# [EDIT REGION] mission controller - modify ONLY this block
# ===========================================================================


def controller(t, pose, env):
    """
    Straight‑forward reactive controller.

    * If an obstacle is detected inside a forward safety cone, the robot turns
      away from the *closest* obstacle (slow forward motion, aggressive turn).
    * Otherwise it steers toward the goal using a simple proportional controller.
    * Forward speed is reduced when the heading error is large or when the robot
      is close to the goal.
    * The mission ends (done=True) when both position and yaw are inside the
      tolerances defined in ``MISSION``.
    """
    # ----------------------------------------------------------------------
    # unpack pose and goal
    # ----------------------------------------------------------------------
    x, y, yaw = pose                     # robot pose in world frame
    goal_x, goal_y, goal_yaw = GOAL       # goal pose in world frame

    # ----------------------------------------------------------------------
    # helper – angle wrap to [-π, π]
    # ----------------------------------------------------------------------
    def wrap(a):
        return (a + math.pi) % (2 * math.pi) - math.pi

    # ----------------------------------------------------------------------
    # geometric data to goal
    # ----------------------------------------------------------------------
    dx = goal_x - x
    dy = goal_y - y
    distance_to_goal = math.hypot(dx, dy)
    angle_to_goal = math.atan2(dy, dx)          # world heading toward goal
    heading_error = wrap(angle_to_goal - yaw)   # error expressed in robot frame

    # ----------------------------------------------------------------------
    # parameters
    # ----------------------------------------------------------------------
    MAX_SPEED = 1.2            # m/s – top speed
    MAX_ANG = 1.2              # rad/s – top angular speed
    KP_ANG = 2.0               # proportional gain for heading error
    SAFETY_DIST = 0.9          # m – front obstacle distance that triggers avoidance
    CLOSE_DIST = 0.4           # m – stop forward motion when this close
    GOAL_SLOW_DIST = 1.0       # m – start slowing when nearer than this
    FRONT_CONE = math.radians(45)  # ±45° front cone for avoidance checks
    TURN_SPEED = 0.6           # forward speed while turning around an obstacle

    # ----------------------------------------------------------------------
    # ray‑cast processing
    # ----------------------------------------------------------------------
    scans = env.raycast_scan()                # [(bearing, distance), ...]
    # Find the closest hit overall (for very‑close stop)
    min_dist_overall = min((d for _, d in scans if d < 6.0), default=6.0)

    # Find the closest hit inside the forward cone
    front_hits = [(b, d) for b, d in scans if abs(b) <= FRONT_CONE and d < 6.0]
    if front_hits:
        bearing_closest, min_front_dist = min(front_hits, key=lambda bd: bd[1])
    else:
        bearing_closest, min_front_dist = 0.0, 6.0

    # ----------------------------------------------------------------------
    # decide motion
    # ----------------------------------------------------------------------
    # Default: head toward goal
    v = MAX_SPEED * max(0.0, 1.0 - abs(heading_error) / (math.pi / 2))
    w = max(-MAX_ANG, min(MAX_ANG, KP_ANG * heading_error))

    # Slow down when we are close to the goal
    if distance_to_goal < GOAL_SLOW_DIST:
        v *= distance_to_goal / GOAL_SLOW_DIST

    # ----------------------------------------------------------------------
    # obstacle avoidance – overrides default when something is too close ahead
    # ----------------------------------------------------------------------
    if min_front_dist < SAFETY_DIST:
        # Turn away from the closest front obstacle (opposite sign of its bearing)
        w = -math.copysign(MAX_ANG, bearing_closest)
        # Keep a small forward component so we can slide around the object
        v = TURN_SPEED

    # If an obstacle is extremely close (any direction), stop forward motion
    if min_dist_overall < CLOSE_DIST:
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