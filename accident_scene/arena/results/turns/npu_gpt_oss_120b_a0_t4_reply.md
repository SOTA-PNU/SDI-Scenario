**`gpt4_carter_run.py`** – only the `[EDIT REGION]` block has been replaced. All other lines of the original file remain unchanged.

```python
# [EDIT REGION] mission controller - modify ONLY this block
# ===========================================================================


def _wrap_angle(a):
    """Wrap angle to the interval [-π, π]."""
    while a > math.pi:
        a -= 2.0 * math.pi
    while a < -math.pi:
        a += 2.0 * math.pi
    return a


def controller(t, pose, env):
    """
    Robust proportional controller with a simple potential‑field navigation.

    * Attractive force points toward the goal.
    * Repulsive force pushes away from any obstacle that is closer than
      ``SAFE_DIST`` (≈ 1 m) in the 180° ray‑fan.
    * The summed force is expressed in the robot’s own frame; its bearing
      becomes the angular command.
    * Forward speed is reduced when the robot is not pointing roughly toward
      the resultant direction or when an obstacle is very close ahead.
    * The mission ends when the robot is inside the goal disc **and** its yaw
      error is within the allowed tolerance.
    """
    # ------------------------------------------------------------------
    # unpack current state
    # ------------------------------------------------------------------
    x, y, yaw = pose
    goal_x, goal_y, goal_yaw = GOAL

    # ------------------------------------------------------------------
    # termination test
    # ------------------------------------------------------------------
    dx = goal_x - x
    dy = goal_y - y
    dist_to_goal = math.hypot(dx, dy)
    yaw_err = _wrap_angle(goal_yaw - yaw)

    if (dist_to_goal <= MISSION["position_tolerance_m"]
            and abs(yaw_err) <= MISSION["yaw_tolerance_rad"]):
        return 0.0, 0.0, True

    # ------------------------------------------------------------------
    # parameters
    # ------------------------------------------------------------------
    MAX_SPEED = 0.9          # m/s
    MAX_ANG = 1.2            # rad/s
    KP_ANG = 1.0             # gain for the summed bearing
    SAFE_DIST = 1.0          # start repelling when an object is < 1 m
    REP_GAIN = 1.2           # strength of repulsive force
    ATTRACTION_GAIN = 1.0    # strength of attractive force toward goal

    # ------------------------------------------------------------------
    # attractive vector (world → robot frame)
    # ------------------------------------------------------------------
    # Vector from robot to goal in world coordinates
    goal_world_x = dx
    goal_world_y = dy
    # Rotate it into the robot’s local frame (x = forward, y = left)
    cos_y = math.cos(yaw)
    sin_y = math.sin(yaw)
    goal_r_x =  cos_y * goal_world_x + sin_y * goal_world_y
    goal_r_y = -sin_y * goal_world_x + cos_y * goal_world_y
    # Normalise (avoid division by zero)
    goal_norm = math.hypot(goal_r_x, goal_r_y) or 1.0
    goal_r_x *= ATTRACTION_GAIN / goal_norm
    goal_r_y *= ATTRACTION_GAIN / goal_norm

    # ------------------------------------------------------------------
    # repulsive vector from ray‑fan
    # ------------------------------------------------------------------
    scan = env.raycast_scan()          # [(bearing, distance), ...]
    rep_r_x = 0.0
    rep_r_y = 0.0
    front_min = 6.0                    # keep track of the closest thing straight ahead

    for bearing, dist in scan:
        # clamp distance to max range (unhit beams)
        if dist >= 6.0:
            continue

        # keep the closest distance directly ahead (|bearing| <= 30°)
        if abs(bearing) <= 0.523:      # 30° ≈ 0.523 rad
            front_min = min(front_min, dist)

        if dist < SAFE_DIST:
            # Linear repulsion strength that grows the nearer we are
            strength = (SAFE_DIST - dist) / SAFE_DIST
            # Repulsive direction is opposite to the bearing
            rep_r_x += -math.cos(bearing) * strength * REP_GAIN
            rep_r_y += -math.sin(bearing) * strength * REP_GAIN

    # ------------------------------------------------------------------
    # combine attractive and repulsive components
    # ------------------------------------------------------------------
    total_x = goal_r_x + rep_r_x
    total_y = goal_r_y + rep_r_y

    # Desired heading in robot frame (bearing relative to forward axis)
    desired_bearing = math.atan2(total_y, total_x)

    # ------------------------------------------------------------------
    # angular command
    # ------------------------------------------------------------------
    w = KP_ANG * desired_bearing
    w = max(-MAX_ANG, min(MAX_ANG, w))

    # ------------------------------------------------------------------
    # speed command
    # ------------------------------------------------------------------
    # Reduce speed when we are not pointing toward the resultant direction
    # (cosine factor) and when an obstacle is close ahead.
    forward_factor = max(0.0, math.cos(desired_bearing))
    # Additional slowdown if something is directly in front
    if front_min < 0.6:
        front_factor = front_min / 0.6          # 0 → 1
    else:
        front_factor = 1.0

    # Scale speed with distance to goal (so we slow down near the end)
    goal_factor = min(1.0, dist_to_goal / 5.0)

    v = MAX_SPEED * forward_factor * front_factor * goal_factor
    v = max(0.0, min(MAX_SPEED, v))

    return v, w, False


# ========================= [END EDIT REGION] ===============================
```