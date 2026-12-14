```python
# [EDIT REGION] mission controller - modify ONLY this block
# ===========================================================================


def _wrap_angle(a):
    """Wrap angle to the interval [-π, π]."""
    while a > math.pi:
        a -= 2 * math.pi
    while a < -math.pi:
        a += 2 * math.pi
    return a


def controller(t, pose, env):
    """
    Proportional‑plus‑repulsive controller.

    * Drive toward the goal.
    * For every ray that hits something closer than REPEL_RANGE, generate a
      repulsive angular offset that pushes the robot away from the obstacle.
    * Combine the attractive heading (to the goal) with the summed repulsive
      offset, then apply a simple proportional law on the resulting heading
      error.
    * Stop when the robot is inside the position‑ and yaw‑tolerances.
    """
    # ----------------------------------------------------------------------
    # Tunable parameters (kept modest to stay inside the 120 s budget)
    # ----------------------------------------------------------------------
    MAX_SPEED = 1.2               # m s⁻¹
    MAX_TURN = 1.0                # rad s⁻¹
    REPEL_RANGE = 2.0             # m – start repelling when something is this close
    SAFE_FRONT = 0.8              # m – if something is this close straight ahead, slow down
    KP_HEADING = 2.5              # proportional gain on heading error
    KP_REPEL = 1.2                # gain for repulsive angular contribution
    # ----------------------------------------------------------------------

    # unpack current pose and goal
    x, y, yaw = pose
    goal_x, goal_y, goal_yaw = GOAL

    # distance & bearing to goal (world frame)
    dx = goal_x - x
    dy = goal_y - y
    dist_to_goal = math.hypot(dx, dy)
    goal_bearing = math.atan2(dy, dx)          # absolute bearing
    goal_error = _wrap_angle(goal_bearing - yaw)  # error relative to robot heading

    # success test – position AND yaw within tolerances
    if (dist_to_goal <= MISSION["position_tolerance_m"] and
            abs(_wrap_angle(goal_yaw - yaw)) <= MISSION["yaw_tolerance_rad"]):
        return 0.0, 0.0, True

    # ----------------------------------------------------------------------
    # 1)  Scan for obstacles and build a repulsive angular offset
    # ----------------------------------------------------------------------
    scans = env.raycast_scan()
    repulsive_offset = 0.0
    front_too_close = False

    for bearing, distance in scans:
        # distance == max_range (6.0) means no hit – ignore
        if distance >= REPEL_RANGE:
            continue

        # weight grows the closer the obstacle
        influence = (REPEL_RANGE - distance) / REPEL_RANGE  # in (0,1]

        # repulsive direction is opposite to the bearing
        # (+) bearing => obstacle on left => turn right => negative offset
        # (-) bearing => obstacle on right => turn left => positive offset
        repulsive_offset += -math.copysign(1.0, bearing) * influence

        # check very close obstacle directly ahead (±15°)
        if abs(bearing) < math.radians(15) and distance < SAFE_FRONT:
            front_too_close = True

    # combine attractive and repulsive components
    desired_heading_error = goal_error + KP_REPEL * repulsive_offset
    desired_heading_error = _wrap_angle(desired_heading_error)

    # ----------------------------------------------------------------------
    # 2)  Compute command velocities
    # ----------------------------------------------------------------------
    # angular velocity – proportional on the combined error
    w = max(-MAX_TURN, min(MAX_TURN, KP_HEADING * desired_heading_error))

    # forward speed – reduce when we need to turn sharply or when something is
    # very close ahead
    speed_factor = 1.0 - min(1.0, abs(desired_heading_error) / (math.pi / 2))
    v = MAX_SPEED * speed_factor

    if front_too_close:
        # very conservative forward motion when something is right in front
        v = 0.1

    # ensure we keep moving forward (no reverse) and respect a minimum forward
    # speed when we are roughly aligned with the goal
    if abs(desired_heading_error) < math.radians(10):
        v = MAX_SPEED

    return v, w, False


# ========================= [END EDIT REGION] ===============================
```