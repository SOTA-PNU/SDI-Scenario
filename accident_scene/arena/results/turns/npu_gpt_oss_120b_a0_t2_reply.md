**`gpt4_carter_run.py`** (only the `[EDIT REGION]` block has been changed)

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
    Proportional goal‑seeking controller with very lightweight reactive
    obstacle avoidance.

    * Drive toward the goal while keeping a modest forward speed.
    * Scan the 180° fan; if anything is closer than ``SAFE_DIST`` in the
      forward sector, turn toward the side that offers the larger clearance.
    * Stop (and set ``done=True``) when the robot is inside the goal disc and
      its yaw is within the allowed tolerance.
    """
    # ----------------------------------------------------------------------
    # unpack state
    # ----------------------------------------------------------------------
    x, y, yaw = pose
    goal_x, goal_y, goal_yaw = GOAL

    # ----------------------------------------------------------------------
    # termination test
    # ----------------------------------------------------------------------
    dx = goal_x - x
    dy = goal_y - y
    dist_to_goal = math.hypot(dx, dy)
    yaw_err = _wrap_angle(goal_yaw - yaw)

    if (dist_to_goal <= MISSION["position_tolerance_m"]
            and abs(yaw_err) <= MISSION["yaw_tolerance_rad"]):
        # Goal reached – stop and signal completion.
        return 0.0, 0.0, True

    # ----------------------------------------------------------------------
    # sensor processing
    # ----------------------------------------------------------------------
    scan = env.raycast_scan()          # [(bearing, distance), ...]
    MAX_RANGE = 6.0

    # safety distance – if something is nearer we must react
    SAFE_DIST = 0.8

    # find the minimum distance in three angular regions
    front_min = MAX_RANGE   # |bearing| <= 30°
    left_min = MAX_RANGE    # bearing > 0
    right_min = MAX_RANGE   # bearing < 0

    for bearing, distance in scan:
        # clamp distance to max range (unhit beams)
        d = distance
        # front sector (±30° ≈ 0.523 rad)
        if abs(bearing) <= 0.523:
            front_min = min(front_min, d)
        # left side (bearing > 0)
        if bearing > 0.0:
            left_min = min(left_min, d)
        # right side (bearing < 0)
        if bearing < 0.0:
            right_min = min(right_min, d)

    # ----------------------------------------------------------------------
    # controller parameters
    # ----------------------------------------------------------------------
    MAX_SPEED = 0.8          # m/s
    MAX_ANG = 1.2            # rad/s
    KP_ANG = 1.2             # proportional gain for heading error
    KP_TURN = 1.0            # gain for clearance‑based turning

    # ----------------------------------------------------------------------
    # heading‑to‑goal term
    # ----------------------------------------------------------------------
    desired_yaw = math.atan2(dy, dx)
    heading_err = _wrap_angle(desired_yaw - yaw)
    w_heading = KP_ANG * heading_err

    # ----------------------------------------------------------------------
    # obstacle‑avoidance term
    # ----------------------------------------------------------------------
    # If something is closer than SAFE_DIST in front, turn toward the side
    # that has the larger clearance.
    if front_min < SAFE_DIST:
        # turn direction = positive when left side is clearer
        turn_dir = left_min - right_min          # >0 → turn left
        w_avoid = KP_TURN * turn_dir
        # limit avoidance turn rate
        w_avoid = max(-MAX_ANG, min(MAX_ANG, w_avoid))
        # blend the two angular commands (avoidance dominates)
        w = w_avoid
        # keep a tiny forward motion to stay alive but do not advance into
        # the obstacle
        v = 0.15 * (front_min / SAFE_DIST)        # slower when very close
    else:
        # no immediate obstacle → use heading control
        w = w_heading
        # speed proportional to distance and to how well we are facing the goal
        speed_factor = max(0.0, math.cos(heading_err))   # slow when off‑axis
        v = MAX_SPEED * speed_factor * min(1.0, dist_to_goal / 5.0)

    # ----------------------------------------------------------------------
    # clamp commands
    # ----------------------------------------------------------------------
    w = max(-MAX_ANG, min(MAX_ANG, w))
    v = max(0.0, min(MAX_SPEED, v))

    return v, w, False


# ========================= [END EDIT REGION] ===============================
```

**What changed**

1. **Termination** – unchanged, still stops when inside the goal disc and yaw tolerance.
2. **Sensor processing** – extracts the closest obstacle distances in the front, left, and right sectors.
3. **Reactive avoidance** – if anything is nearer than `SAFE_DIST` (0.8 m) directly ahead, the controller turns toward the side with the larger clearance (`left_min - right_min`). The avoidance angular command overrides the pure heading command, and forward speed is reduced proportionally to the clearance.
4. **Goal‑seeking** – when the forward sector is clear, a proportional heading controller (`KP_ANG`) drives the robot toward the goal. Speed is limited by distance to the goal and by how well the robot is already facing it.
5. **Clamping** – ensures commands stay within the allowed limits.

This logic provides a stronger, side‑aware reaction to nearby boxes, preventing the early collision with *arena_box_01* while still guiding the robot toward the goal. The rest of the file remains exactly as provided.