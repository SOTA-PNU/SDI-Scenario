```python
# [EDIT REGION] mission controller - modify ONLY this block
# ===========================================================================


def _wrap_angle(a):
    """Wrap angle to [-pi, pi]."""
    while a > math.pi:
        a -= 2 * math.pi
    while a < -math.pi:
        a += 2 * math.pi
    return a


def controller(t, pose, env):
    """
    Simple waypoint‑follow controller with a tiny reactive layer.

    Waypoints (relative to the start):
        0) (start_x,   -2.0)   # go north a little, clear the first box
        1) (   8.0,   -2.0)   # go east across the arena
        2) (   8.0,  16.5)   # go north to the goal (final alignment handled separately)

    The controller keeps an internal state (a dict stored on the function
    object) so that it knows which waypoint it is currently heading for.
    A very small reactive check stops the robot and turns it away if an
    obstacle is detected within `obs_stop_dist` directly ahead.
    """
    # ------------------------------------------------------------------ #
    # initialise persistent state on first call
    if not hasattr(controller, "state"):
        controller.state = {
            "waypoints": [
                (START[0], -2.0),   # northward leg
                (8.0, -2.0),        # eastward leg
                (8.0, 16.5),        # final northward leg
                "DONE",             # sentinel
            ],
            "idx": 0,               # current waypoint index
        }

    state = controller.state
    waypoints = state["waypoints"]
    idx = state["idx"]

    # ------------------------------------------------------------------ #
    # unpack current pose
    x, y, yaw = pose

    # ------------------------------------------------------------------ #
    # termination: we have reached the final waypoint and are correctly oriented
    goal_x, goal_y, goal_yaw = GOAL
    pos_tol = MISSION["position_tolerance_m"]
    yaw_tol = MISSION["yaw_tolerance_rad"]
    if idx >= len(waypoints) - 1:   # last real waypoint reached
        # check final position & yaw
        if math.hypot(x - goal_x, y - goal_y) <= pos_tol and \
           abs(_wrap_angle(yaw - goal_yaw)) <= yaw_tol:
            return 0.0, 0.0, True
        # otherwise treat the goal itself as the current target
        target_x, target_y = goal_x, goal_y
    else:
        target = waypoints[idx]
        # safety: if the sentinel "DONE" somehow appears, just stop
        if target == "DONE":
            return 0.0, 0.0, True
        target_x, target_y = target

    # ------------------------------------------------------------------ #
    # check if we have arrived at the current waypoint (position tolerance only)
    if math.hypot(x - target_x, y - target_y) <= pos_tol:
        # advance to next waypoint
        state["idx"] = idx + 1
        # recompute target after advancing
        return controller(t, pose, env)   # recursive call with updated state

    # ------------------------------------------------------------------ #
    # compute desired heading toward the current target
    dx = target_x - x
    dy = target_y - y
    desired_yaw = math.atan2(dy, dx)

    # ------------------------------------------------------------------ #
    # reactive obstacle avoidance (very short range)
    scan = env.raycast_scan()
    obs_stop_dist = 0.55          # meters – stop and turn if something this close
    turn_away = 0.0
    for bearing, dist in scan:
        if dist < obs_stop_dist:
            # obstacle on the left (bearing > 0) → turn right, and vice‑versa
            turn_dir = -1.0 if bearing > 0 else 1.0
            # influence grows as distance shrinks
            influence = (obs_stop_dist - dist) / obs_stop_dist
            turn_away += turn_dir * influence * 1.5   # up to ±1.5 rad/s
    # ------------------------------------------------------------------ #
    # angular control (P controller) + avoidance term
    kp_ang = 2.0
    max_ang = 1.5
    yaw_error = _wrap_angle(desired_yaw - yaw)
    angular = kp_ang * yaw_error
    angular = max(-max_ang, min(max_ang, angular))
    angular += turn_away
    angular = max(-max_ang, min(max_ang, angular))

    # ------------------------------------------------------------------ #
    # speed control
    base_speed = 1.6                     # m/s – reasonably quick
    # slower when we need to turn sharply
    speed = base_speed * (1.0 - min(1.0, abs(yaw_error) / (math.pi / 2)))
    # if we are actively avoiding an obstacle, cut speed proportionally
    if turn_away != 0.0:
        speed *= 0.3                     # keep a low crawl while turning away

    # slow down when we are close to the target (for smoother switching)
    dist_to_target = math.hypot(dx, dy)
    if dist_to_target < 1.0:
        speed *= dist_to_target / 1.0

    speed = max(0.0, speed)              # safety clamp

    # ------------------------------------------------------------------ #
    return speed, angular, False


# ========================= [END EDIT REGION] ===============================
```