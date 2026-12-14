**Edited [EDIT REGION] block (to be placed in `base_carter_run.py`)**

```python
# [EDIT REGION] mission controller - modify ONLY this block
# ===========================================================================
# Design summary:
# - Deterministic go‑to‑goal using a simple potential‑field approach.
# - Only the `math` module and the provided `env.raycast_scan()` sensor are used.
# - Attractive vector points toward the goal; obstacles within a 5 m radius
#   generate repulsive vectors (stronger the nearer the obstacle).
# - If an obstacle is detected directly ahead (≤ 0.9 m) the robot stops forward
#   motion and rotates toward the side with more free space.
# - Forward speed is scaled down by proximity to obstacles, alignment with the
#   desired heading, and distance to the goal (linear slowdown inside 2 m).
# - The robot stops when it is within `position_tolerance_m` of the goal and
#   the yaw error is ≤ `yaw_tolerance_rad`, then returns `done=True`.
# - Speed limits: forward ≤ 0.6 m/s, angular ≤ 0.8 rad/s.
# - No randomness, file I/O, threads, or extra imports are used.

def _wrap_angle(angle):
    """Wrap angle to the interval [-π, π]."""
    while angle > math.pi:
        angle -= 2.0 * math.pi
    while angle < -math.pi:
        angle += 2.0 * math.pi
    return angle


def controller(t, pose, env):
    """Navigate from START to GOAL while avoiding obstacles.

    Args:
        t: simulation time (seconds) – unused.
        pose: (x, y, yaw) ground‑truth robot pose.
        env: arena harness providing `raycast_scan()`.

    Returns:
        (v, w, done): forward speed [m/s], yaw rate [rad/s], termination flag.
    """
    # ----------------------------------------------------------------------
    # Unpack pose and mission parameters
    # ----------------------------------------------------------------------
    x, y, yaw = pose
    goal_x, goal_y, goal_yaw = GOAL
    pos_tol = MISSION["position_tolerance_m"]
    yaw_tol = MISSION["yaw_tolerance_rad"]

    # Vector to goal (world frame)
    dx = goal_x - x
    dy = goal_y - y
    dist_to_goal = math.hypot(dx, dy)
    goal_heading = math.atan2(dy, dx)                # world‑frame heading to goal
    yaw_error_to_goal = _wrap_angle(goal_yaw - yaw)

    # ----------------------------------------------------------------------
    # Success test
    # ----------------------------------------------------------------------
    if dist_to_goal <= pos_tol and abs(yaw_error_to_goal) <= yaw_tol:
        return 0.0, 0.0, True

    # ----------------------------------------------------------------------
    # Sensor reading (robust wrapper)
    # ----------------------------------------------------------------------
    try:
        scan = env.raycast_scan()                    # [(bearing, distance), ...]
    except Exception:
        # If the sensor fails we stop moving but do not terminate.
        return 0.0, 0.0, False

    # ----------------------------------------------------------------------
    # Tunable parameters
    # ----------------------------------------------------------------------
    max_speed = 0.6               # m/s – forward speed limit (conservative)
    max_angular = 0.8             # rad/s – yaw rate limit
    repulsion_range = 5.0         # m – distance within which obstacles repel
    safety_front = 0.9            # m – safety distance directly ahead
    front_angle_limit = math.radians(30)   # rad – front sector width
    max_range = 6.0               # sensor max range (fixed by spec)

    # ----------------------------------------------------------------------
    # Compute repulsive vector and find the closest obstacle ahead
    # ----------------------------------------------------------------------
    rep_x = 0.0
    rep_y = 0.0
    min_front = max_range          # initialise with max_range (no hit)

    for bearing, distance in scan:
        # Skip beams that see nothing
        if distance >= max_range:
            continue

        # Convert bearing (relative to robot heading) to robot‑frame coordinates
        # Robot frame: +x forward, +y left
        obs_x = distance * math.cos(bearing)
        obs_y = distance * math.sin(bearing)

        # Accumulate repulsion if the obstacle is within the repulsion range
        if distance < repulsion_range:
            # Linear weight: nearer obstacles push harder
            w = (repulsion_range - distance) / repulsion_range
            rep_x -= w * obs_x
            rep_y -= w * obs_y

        # Track the closest obstacle in the narrow front sector
        if abs(bearing) <= front_angle_limit and distance < min_front:
            min_front = distance

    # ----------------------------------------------------------------------
    # Immediate front‑obstacle handling (turn in place)
    # ----------------------------------------------------------------------
    if min_front < safety_front:
        # Estimate free space on each side by summing distances of beams
        left_sum = sum(d for b, d in scan if b > 0 and d < max_range)
        right_sum = sum(d for b, d in scan if b < 0 and d < max_range)

        # Treat a side with no returns as completely free (max_range per beam)
        if left_sum == 0.0:
            left_sum = max_range * len([b for b, d in scan if b > 0])
        if right_sum == 0.0:
            right_sum = max_range * len([b for b, d in scan if b < 0])

        # Turn toward the side with the larger summed distance (more free space)
        if left_sum > right_sum:
            w = max_angular      # positive → turn left
        else:
            w = -max_angular     # negative → turn right
        v = 0.0
        return v, w, False

    # ----------------------------------------------------------------------
    # Combine attractive (goal) and repulsive vectors in robot frame
    # ----------------------------------------------------------------------
    # Goal direction expressed in robot frame (bearing relative to heading)
    goal_bearing = _wrap_angle(goal_heading - yaw)
    goal_vec_x = math.cos(goal_bearing)
    goal_vec_y = math.sin(goal_bearing)

    # Weighted sum – goal has unit weight; repulsion already scaled
    total_x = goal_vec_x + rep_x
    total_y = goal_vec_y + rep_y

    # Desired heading in robot frame
    desired_bearing = math.atan2(total_y, total_x)
    angle_error = _wrap_angle(desired_bearing)   # error relative to current heading

    # ----------------------------------------------------------------------
    # Command generation
    # ----------------------------------------------------------------------
    # Angular velocity: proportional controller, limited to max_angular
    w = max(-max_angular, min(max_angular, 2.0 * angle_error))

    # Speed scaling based on obstacle proximity, alignment, and goal distance
    # 1) Proximity scaling – slower when an obstacle ahead is close
    if min_front < max_range:
        proximity_factor = max(0.0,
                               (min_front - safety_front) /
                               (max_range - safety_front))
    else:
        proximity_factor = 1.0

    # 2) Alignment scaling – slower when we need to turn sharply
    alignment_factor = max(0.0, math.cos(angle_error))

    # 3) Goal‑distance scaling – slow down when very close to the goal
    goal_factor = 1.0
    if dist_to_goal < 2.0:
        goal_factor = dist_to_goal / 2.0

    v = max_speed * proximity_factor * alignment_factor * goal_factor

    # Zero‑out tiny speeds to avoid jitter
    if v < 0.05:
        v = 0.0

    return v, w, False
# ========================= [END EDIT REGION] ===============================
```

**Explanation of changes**

* **Larger repulsion radius (5 m)** – gives the robot a longer “look‑ahead” to steer away from the boxes that caused the previous collisions (e.g., box 04).  
* **Increased front safety distance (0.9 m)** – prevents the robot from driving too close to an obstacle before turning.  
* **Reduced forward speed limit (0.6 m/s)** – makes the robot more controllable in the cluttered arena.  
* **Proximity‑based speed scaling** – slows the robot as the nearest front obstacle approaches, avoiding high‑speed impacts.  
* **Turn‑in‑place logic** – when an obstacle is within the safety front distance, the robot stops forward motion and rotates toward the side with the larger summed free‑space distance, ensuring a safe escape route.  
* **Goal‑distance scaling** – linear slowdown inside 2 m of the goal for a smooth stop.  

All other parts of the file remain unchanged, satisfying the “no‑outside‑edit” rule. This controller is deterministic, uses only `math`, respects the sensor contract, and adheres to the speed and safety limits required by the harness.