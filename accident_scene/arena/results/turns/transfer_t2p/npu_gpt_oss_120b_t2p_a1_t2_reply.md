**EDIT REGION 블록 (전체 파일이 아니라 이 부분만 제출 파일에 삽입됩니다)**  

```python
# [EDIT REGION] mission controller - modify ONLY this block
# ===========================================================================
# Design summary:
# - Deterministic go‑to‑goal using a simple potential‑field approach.
# - Only the `math` module and the provided `env.raycast_scan()` sensor are used.
# - An attractive vector points toward the goal; obstacles within a 2 m
#   radius generate repulsive vectors.
# - If an obstacle is detected directly ahead (≤ 0.6 m) the robot stops forward
#   motion and rotates toward the side with more free space.
# - The robot stops when it is within `position_tolerance_m` of the goal and
#   the yaw error is ≤ `yaw_tolerance_rad`, then returns `done=True`.
# - Speed limits: forward ≤ 1 m/s, angular ≤ 0.8 rad/s.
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
    # Unpack current pose and mission parameters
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
    # Sensor reading (safe wrapper)
    # ----------------------------------------------------------------------
    try:
        scan = env.raycast_scan()                    # [(bearing, distance), ...]
    except Exception:
        # If the sensor fails we stop moving but do not terminate.
        return 0.0, 0.0, False

    # ----------------------------------------------------------------------
    # Tunable parameters
    # ----------------------------------------------------------------------
    max_speed = 1.0               # m/s – forward speed limit
    max_angular = 0.8             # rad/s – yaw rate limit
    repulsion_range = 2.0         # m – distance within which obstacles repel
    min_front_dist = 0.6          # m – safety distance directly ahead
    front_angle_limit = math.radians(15)   # rad – front sector width

    # ----------------------------------------------------------------------
    # Compute repulsive vector from obstacles
    # ----------------------------------------------------------------------
    rep_x = 0.0
    rep_y = 0.0
    min_front = 6.0               # initialise with max_range (no hit)

    for bearing, distance in scan:
        # Skip beams that see nothing
        if distance >= 6.0:
            continue

        # Convert bearing (relative to robot heading) to robot‑frame coordinates
        # Robot frame: +x forward, +y left
        obs_x = distance * math.cos(bearing)
        obs_y = distance * math.sin(bearing)

        # Accumulate repulsion if the obstacle is close enough
        if distance < repulsion_range:
            # Linear weight: nearer obstacles push harder
            w = (repulsion_range - distance) / repulsion_range
            rep_x -= w * obs_x
            rep_y -= w * obs_y

        # Track the closest obstacle in the narrow front sector
        if abs(bearing) <= front_angle_limit and distance < min_front:
            min_front = distance

    # ----------------------------------------------------------------------
    # Immediate front‑obstacle handling
    # ----------------------------------------------------------------------
    if min_front < min_front_dist:
        # Choose turn direction based on summed free space on each side.
        left_sum = sum(d for b, d in scan if b > 0 and d < 6.0)
        right_sum = sum(d for b, d in scan if b < 0 and d < 6.0)

        # If a side has no returns, treat it as completely free (max_range)
        if left_sum == 0.0:
            left_sum = 6.0 * len([b for b, d in scan if b > 0])
        if right_sum == 0.0:
            right_sum = 6.0 * len([b for b, d in scan if b < 0])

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

    # Weighted sum – goal has unit weight, repulsion already scaled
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

    # Forward speed: scaled by alignment and distance to goal
    alignment_factor = max(0.0, math.cos(angle_error))
    speed_factor = alignment_factor
    if dist_to_goal < 2.0:
        # Linear slowdown when approaching the goal
        speed_factor *= (dist_to_goal / 2.0)
    v = max_speed * speed_factor

    # Zero‑out tiny speeds to avoid jitter
    if v < 0.05:
        v = 0.0

    return v, w, False
# ========================= [END EDIT REGION] ===============================
```