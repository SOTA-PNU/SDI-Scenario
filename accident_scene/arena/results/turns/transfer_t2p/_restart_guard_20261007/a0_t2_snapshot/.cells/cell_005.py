# PURPOSE = 'Create region.py with controller implementation'
exec(open('/work/scratch/head.py').read())
import pathlib, textwrap, os

# Ensure scratch directory exists
scratch_dir = pathlib.Path('/work/scratch')
scratch_dir.mkdir(parents=True, exist_ok=True)

region_path = scratch_dir / 'region.py'

controller_code = '''
"""Controller implementation for the ACCIDENT ARENA mission.

Design summary:
- Deterministic goal‑directed controller with obstacle avoidance.
- Uses only the provided `math` module and the ray‑cast sensor.
- Safety distance 0.8 m; stops forward motion when an obstacle is too close.
- Stops when within position (0.75 m) and yaw (0.26 rad) tolerances.
"""

import math

def _wrap_angle(angle):
    """Wrap an angle to the interval [-π, π]."""
    while angle > math.pi:
        angle -= 2.0 * math.pi
    while angle < -math.pi:
        angle += 2.0 * math.pi
    return angle


def controller(t, pose, env):
    """Return (v, w, done) for the robot.

    Args:
        t (float): simulation time in seconds.
        pose (tuple): (x, y, yaw) robot pose in world coordinates.
        env: harness environment providing `raycast_scan`.
    """
    # Unpack pose
    x, y, yaw = pose

    # Goal definition (hard‑coded to match MISSION)
    goal_x, goal_y, goal_yaw = 8.0, 16.5, 1.0138

    # Vector to goal
    dx = goal_x - x
    dy = goal_y - y
    dist_to_goal = math.hypot(dx, dy)
    angle_to_goal = math.atan2(dy, dx)

    # Termination condition
    if dist_to_goal <= 0.75 and abs(_wrap_angle(goal_yaw - yaw)) <= 0.26:
        return 0.0, 0.0, True

    # Sensor scan – guard against unexpected errors
    try:
        scan = env.raycast_scan()
    except Exception:
        scan = []

    # Safety parameters
    SAFE_DIST = 0.8      # meters
    MAX_RANGE = 6.0      # sensor max range (m)

    # Find most open bearing (largest distance)
    best_bearing = 0.0
    best_dist = MAX_RANGE
    for bearing, dist in scan:
        if dist is None or (isinstance(dist, float) and math.isnan(dist)):
            dist = MAX_RANGE
        if dist > best_dist:
            best_dist = dist
            best_bearing = bearing
    clearance_angle = yaw + best_bearing

    # Combine goal direction and clearance direction
    W_GOAL = 1.0
    W_CLEAR = 0.5
    gvx = math.cos(angle_to_goal)
    gvy = math.sin(angle_to_goal)
    cvx = math.cos(clearance_angle)
    cvy = math.sin(clearance_angle)
    comb_x = W_GOAL * gvx + W_CLEAR * cvx
    comb_y = W_GOAL * gvy + W_CLEAR * cvy
    desired_heading = math.atan2(comb_y, comb_x)
    heading_err = _wrap_angle(desired_heading - yaw)

    # Gains
    K_W = 2.0
    MAX_W = 1.0   # rad/s
    V_MAX = 1.0   # m/s

    # Angular velocity (clamped)
    w = max(-MAX_W, min(MAX_W, K_W * heading_err))

    # Forward speed – reduce when not facing target direction
    if abs(heading_err) > math.pi / 2:
        v = 0.0
    else:
        v = V_MAX * max(0.0, math.cos(heading_err))

    # Front‑cone obstacle avoidance (15° either side)
    FRONT_ANGLE = math.radians(15)
    min_front_dist = MAX_RANGE
    for bearing, dist in scan:
        if dist is None or (isinstance(dist, float) and math.isnan(dist)):
            continue
        if abs(bearing) <= FRONT_ANGLE and dist < min_front_dist:
            min_front_dist = dist
    if min_front_dist < SAFE_DIST:
        # Too close – stop forward motion and turn away
        v = 0.0
        # Determine side with more clearance
        left_sum = right_sum = 0.0
        left_cnt = right_cnt = 0
        for bearing, dist in scan:
            if dist is None or (isinstance(dist, float) and math.isnan(dist)):
                continue
            if bearing > 0:
                left_sum += dist
                left_cnt += 1
            elif bearing < 0:
                right_sum += dist
                right_cnt += 1
        left_avg = left_sum / left_cnt if left_cnt else MAX_RANGE
        right_avg = right_sum / right_cnt if right_cnt else MAX_RANGE
        if left_avg > right_avg:
            w = MAX_W   # turn left
        else:
            w = -MAX_W  # turn right

    return v, w, False
'''

# Write region.py
region_path.write_text(controller_code)
print(f'Wrote {region_path}')

# Summary for notes
notes_path = scratch_dir / 'notes.md'
with notes_path.open('a') as f:
    f.write('\n- Created region.py with controller implementation.\n')

print('요약: region.py 작성 및 notes 기록')