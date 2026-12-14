**Revised `[EDIT REGION]` (replace the entire block between the markers with the code below):**

```python
def _wrap_angle(a):
    """Wrap angle to [-π, π]."""
    while a > math.pi:
        a -= 2.0 * math.pi
    while a < -math.pi:
        a += 2.0 * math.pi
    return a


def controller(t, pose, env):
    """
    Potential‑field style controller.

    * Attractive force pulls toward the goal.
    * Repulsive force pushes away from any obstacle inside REPEL_RANGE.
    * If an obstacle is directly ahead closer than STOP_DIST, forward motion is
      halted to avoid a collision.
    * Completion is reported when both position and yaw are within the tolerances.
    """
    # ----------------------------------------------------------------------
    # Parameters – tuned for safety & speed
    # ----------------------------------------------------------------------
    MAX_SPEED = 1.0               # m/s
    MAX_ANG_SPEED = 1.0           # rad/s
    K_ATT = 1.0                   # attractive gain
    K_REP = 0.8                   # repulsive gain
    REPEL_RANGE = 2.0             # start repelling when obstacle < this (m)
    STOP_DIST = 0.5               # stop forward if obstacle < this (m)
    FORWARD_CONE = math.radians(20)   # +/- cone used for stop‑ahead check
    Kp_ang = 1.5                  # proportional gain for heading error
    # ----------------------------------------------------------------------

    x, y, yaw = pose
    goal_x, goal_y, goal_yaw = GOAL

    # ---------- Goal achievement test --------------------------------------
    dx = goal_x - x
    dy = goal_y - y
    dist_to_goal = math.hypot(dx, dy)
    yaw_err_to_goal = _wrap_angle(goal_yaw - yaw)

    if (dist_to_goal <= MISSION["position_tolerance_m"] and
            abs(yaw_err_to_goal) <= MISSION["yaw_tolerance_rad"]):
        return 0.0, 0.0, True

    # ---------- Attractive force (world → robot frame) ----------------------
    # Vector to goal in world frame
    vec_wx = dx
    vec_wy = dy
    # Rotate into robot frame (negative yaw)
    cos_y = math.cos(-yaw)
    sin_y = math.sin(-yaw)
    att_rx = cos_y * vec_wx - sin_y * vec_wy
    att_ry = sin_y * vec_wx + cos_y * vec_wy
    # Normalise and scale
    att_norm = math.hypot(att_rx, att_ry) + 1e-6
    att_fx = (att_rx / att_norm) * K_ATT
    att_fy = (att_ry / att_norm) * K_ATT

    # ---------- Repulsive force from laser scan ----------------------------
    scan = env.raycast_scan()
    rep_fx = 0.0
    rep_fy = 0.0
    closest_forward = None  # for stop‑ahead logic

    for bearing, dist in scan:
        # Stop‑ahead check (only beams roughly in front)
        if abs(bearing) <= FORWARD_CONE:
            if (closest_forward is None) or (dist < closest_forward):
                closest_forward = dist

        # Repulsion only within REPEL_RANGE
        if dist < REPEL_RANGE:
            # Influence grows as distance shrinks
            influence = (1.0 / dist - 1.0 / REPEL_RANGE) / (dist * dist)
            mag = K_REP * influence
            # Direction opposite to obstacle (bearing gives direction to obstacle)
            rep_fx += -mag * math.cos(bearing)
            rep_fy += -mag * math.sin(bearing)

    # ---------- Combine forces ---------------------------------------------
    fx = att_fx + rep_fx
    fy = att_fy + rep_fy

    # Desired heading in robot frame is the direction of the total force
    desired_heading = math.atan2(fy, fx)  # 0 points forward
    heading_error = _wrap_angle(desired_heading)  # robot heading is 0 in its own frame

    # Angular command – proportional to heading error, clamped
    w = max(-MAX_ANG_SPEED,
            min(MAX_ANG_SPEED, Kp_ang * heading_error))

    # Forward speed – reduced when we need to turn sharply
    speed_factor = max(0.0, 1.0 - min(1.0, abs(heading_error) / (math.pi / 2)))
    v = MAX_SPEED * speed_factor

    # If something is too close straight ahead, stop forward motion
    if closest_forward is not None and closest_forward < STOP_DIST:
        v = 0.0

    return v, w, False
```