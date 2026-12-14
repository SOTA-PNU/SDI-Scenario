# PURPOSE = 'Write controller code into scratch/region.py'
exec(open('/work/scratch/head.py').read())
import pathlib, textwrap, json, os
region_path = pathlib.Path('/work/scratch/region.py')
region_code = '''
import math

# ---------------------------------------------------------------------------
# Constants (units: meters, radians, seconds)
V_MAX = 1.0               # maximum forward speed [m/s]
W_MAX = 1.0               # maximum angular speed [rad/s]
SAFE_DIST = 0.8           # distance at which repulsion starts [m]
MIN_FRONT_DIST = 0.2      # distance considered too close to stop forward motion [m]
GOAL_POS = (8.0, 16.5)    # (x, y) of the goal
GOAL_YAW = 1.0138         # goal orientation [rad]
POS_TOL = 0.75            # position tolerance [m]
YAW_TOL = 0.26            # yaw tolerance [rad]
MAX_RANGE = 6.0           # raycast max range (no hit) [m]

# ---------------------------------------------------------------------------
def _wrap_angle(a):
    """Wrap angle to the interval [-π, π]."""
    while a > math.pi:
        a -= 2 * math.pi
    while a < -math.pi:
        a += 2 * math.pi
    return a

def _clamp(v, lo, hi):
    """Clamp a value between lo and hi."""
    return max(lo, min(hi, v))

# ---------------------------------------------------------------------------
def controller(t, pose, env):
    """Potential‑field controller for the ACCIDENT ARENA mission.

    Args:
        t (float): simulation time since mission start (seconds)
        pose (tuple): (x, y, yaw) robot pose in world coordinates
        env: harness environment providing `raycast_scan`

    Returns:
        (v, w, done): forward speed [m/s], angular speed [rad/s],
                      and a boolean indicating mission completion.
    """
    x, y, yaw = pose

    # ----- Goal check -------------------------------------------------------
    dx = GOAL_POS[0] - x
    dy = GOAL_POS[1] - y
    dist_to_goal = math.hypot(dx, dy)
    yaw_error = _wrap_angle(GOAL_YAW - yaw)

    if dist_to_goal <= POS_TOL and abs(yaw_error) <= YAW_TOL:
        # Goal reached – stop and signal completion
        return 0.0, 0.0, True

    # ----- Sensor scan -------------------------------------------------------
    # Returns list of (bearing, distance) where bearing is relative to heading.
    try:
        scan = env.raycast_scan()
    except Exception:
        scan = []   # defensive: treat malformed data as empty
    if not isinstance(scan, list):
        scan = []

    # ----- Repulsive field from nearby obstacles -----------------------------
    rep_x = 0.0
    rep_y = 0.0
    for bearing, distance in scan:
        if not isinstance(bearing, (int, float)) or not isinstance(distance, (int, float)):
            continue
        # Ignore max‑range readings (no obstacle)
        if distance >= MAX_RANGE:
            continue
        if distance < SAFE_DIST:
            # Linear weight: larger when obstacle is closer
            w = (SAFE_DIST - distance) / SAFE_DIST
            # Direction away from the obstacle
            away_dir = yaw + bearing + math.pi
            rep_x += w * math.cos(away_dir)
            rep_y += w * math.sin(away_dir)

    # ----- Attractive field toward the goal ----------------------------------
    att_dir = math.atan2(dy, dx)
    att_x = math.cos(att_dir)
    att_y = math.sin(att_dir)

    # ----- Combine attractive and repulsive vectors -------------------------
    total_x = att_x + rep_x
    total_y = att_y + rep_y
    if total_x == 0.0 and total_y == 0.0:
        # No clear direction – keep current heading
        desired_angle = yaw
    else:
        desired_angle = math.atan2(total_y, total_x)

    # ----- Angular command ---------------------------------------------------
    ang_err = _wrap_angle(desired_angle - yaw)
    w = _clamp(2.0 * ang_err, -W_MAX, W_MAX)   # proportional gain = 2.0

    # ----- Linear speed command ---------------------------------------------
    # Alignment factor: reduce speed when not facing the desired direction
    align_factor = max(0.0, math.cos(ang_err))

    # Find nearest obstacle in a forward cone (±30°)
    cone_half = math.radians(30)
    front_dist = MAX_RANGE
    for bearing, distance in scan:
        if not isinstance(bearing, (int, float)) or not isinstance(distance, (int, float)):
            continue
        if abs(bearing) <= cone_half and distance < front_dist:
            front_dist = distance

    # Scale speed based on front obstacle distance
    if front_dist < MIN_FRONT_DIST:
        speed_factor = 0.0
    elif front_dist < SAFE_DIST:
        speed_factor = (front_dist - MIN_FRONT_DIST) / (SAFE_DIST - MIN_FRONT_DIST)
    else:
        speed_factor = 1.0

    v = _clamp(V_MAX * align_factor * speed_factor, 0.0, V_MAX)

    # ----- Return command ----------------------------------------------------
    return v, w, False
''' 
region_path.write_text(region_code)
print('[exit 0, 0.0 s]')
