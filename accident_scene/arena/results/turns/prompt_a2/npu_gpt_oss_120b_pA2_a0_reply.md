**`gpt4_oss_carter_run.py`** (the complete file – only the `[EDIT REGION]` block is changed)

```python
# [EDIT REGION] mission controller - modify ONLY this block
# ===========================================================================

# ---------------------------------------------------------------------------
# Simple waypoint‑following controller
# ---------------------------------------------------------------------------
# The robot moves from START to GOAL while avoiding the static boxes that are
# listed in MISSION["boxes"].  A small set of intermediate way‑points is
# defined manually; they are chosen to keep a safe clearance (≈0.5 m) from every
# box and from the arena walls.  The controller keeps track of the current
# waypoint, steers toward it with a proportional heading controller and drives
# forward with a proportional distance controller.  A very light obstacle
# avoidance layer reduces speed when something is detected within 1 m in front
# of the robot.
# ---------------------------------------------------------------------------

# ---- configuration ---------------------------------------------------------
# Proportional gains
_KP_ANGLE = 2.0          # [rad/(rad)] – heading error → angular speed
_KP_DIST  = 0.6          # [1/s]       – distance error → forward speed
_MAX_V    = 0.8          # [m/s]      – speed limit
_MAX_W    = 1.0          # [rad/s]    – turn rate limit
_ANGLE_THR = 0.2         # [rad]      – start moving forward only if heading error < this
_OBSTACLE_DIST = 1.0     # [m]        – distance at which we start slowing down
_OBSTACLE_SLOW = 0.3     # [m/s]      – reduced speed when obstacle is close

# Tolerances (the same values are used by the harness)
_POS_TOL  = MISSION["position_tolerance_m"]   # 0.75 m
_YAW_TOL  = MISSION["yaw_tolerance_rad"]      # 0.26 rad

# ---------------------------------------------------------------------------
# Way‑points (x, y).  They are ordered from START to GOAL.
# ---------------------------------------------------------------------------
# The layout (see MISSION["boxes"]) suggests a “go north, then east, then north”
# pattern that threads between the boxes with a comfortable margin.
_WAYPOINTS = [
    (-8.0, -5.0),   # clear the cluster around the start (boxes 13, 00)
    (-5.0, -2.0),   # slip between boxes 00 and 01
    (-2.5,  1.0),   # pass left of box 02
    ( 1.0,  3.0),   # go under the long box 03 (width 5 m, depth 0.8 m)
    ( 4.0,  5.0),   # move right of boxes 04 & 05
    ( 6.0,  9.0),   # clear the middle‑row boxes 07,08
    ( 8.0, 13.0),   # head toward the large box 06, keep a margin on its left
    ( 8.0, 16.5),   # final goal (same as GOAL position)
]

# State variables – they survive across controller calls
_current_wp_idx = 0   # index in _WAYPOINTS we are currently heading for

def _normalize_angle(a):
    """Wrap angle to [-π, π]."""
    while a >  math.pi: a -= 2*math.pi
    while a < -math.pi: a += 2*math.pi
    return a

def controller(t, pose, env):
    """
    Way‑point follower with simple obstacle avoidance.

    Returns (v, w, done) where:
        v   – forward speed [m/s]
        w   – yaw rate   [rad/s]
        done – True when the robot has reached the goal with the required yaw.
    """
    global _current_wp_idx

    x, y, yaw = pose

    # -----------------------------------------------------------------------
    # 1)  Goal handling – when we are on the last waypoint we also need to
    #     align to the goal yaw.
    # -----------------------------------------------------------------------
    goal_x, goal_y, goal_yaw = GOAL
    if _current_wp_idx >= len(_WAYPOINTS):
        # Already past the last waypoint – just align yaw and stop.
        yaw_err = _normalize_angle(goal_yaw - yaw)
        w = max(-_MAX_W, min(_MAX_W, _KP_ANGLE * yaw_err))
        v = 0.0
        done = (abs(yaw_err) <= _YAW_TOL)
        return v, w, done

    # -----------------------------------------------------------------------
    # 2)  Select current waypoint (or the final goal if we are on the last)
    # -----------------------------------------------------------------------
    wp_x, wp_y = _WAYPOINTS[_current_wp_idx]

    # If we are at the final waypoint (which is the same as the goal position)
    # we switch to the goal‑alignment mode.
    if _current_wp_idx == len(_WAYPOINTS) - 1:
        wp_x, wp_y = goal_x, goal_y

    # -----------------------------------------------------------------------
    # 3)  Compute distance and heading to the waypoint
    # -----------------------------------------------------------------------
    dx = wp_x - x
    dy = wp_y - y
    dist = math.hypot(dx, dy)
    target_yaw = math.atan2(dy, dx)
    yaw_err = _normalize_angle(target_yaw - yaw)

    # -----------------------------------------------------------------------
    # 4)  Check if we have reached the current waypoint
    # -----------------------------------------------------------------------
    if dist <= _POS_TOL:
        # Way‑point reached – advance to the next one
        _current_wp_idx += 1
        # If this was the last waypoint we will handle alignment on the next call
        return 0.0, 0.0, False

    # -----------------------------------------------------------------------
    # 5)  Simple obstacle avoidance: look ahead with the ray‑cast scanner.
    #    If anything is closer than _OBSTACLE_DIST directly ahead,
    #    reduce forward speed.
    # -----------------------------------------------------------------------
    # Scan returns a list of (bearing, distance) pairs.
    scan = env.raycast_scan()
    # Find the smallest distance in a forward cone of ±15° (≈0.26 rad)
    min_front_dist = min(
        (d for bearing, d in scan if abs(bearing) < 0.26),
        default=6.0
    )
    if min_front_dist < _OBSTACLE_DIST:
        # Slow down proportionally to how close the obstacle is
        v_limit = _OBSTACLE_SLOW * (min_front_dist / _OBSTACLE_DIST)
    else:
        v_limit = _MAX_V

    # -----------------------------------------------------------------------
    # 6)  Compute control commands
    # -----------------------------------------------------------------------
    # Turn towards the waypoint
    w = max(-_MAX_W, min(_MAX_W, _KP_ANGLE * yaw_err))

    # Drive forward only when we are roughly facing the waypoint
    if abs(yaw_err) < _ANGLE_THR:
        v = max(0.0, min(v_limit, _KP_DIST * dist))
    else:
        v = 0.0

    # -----------------------------------------------------------------------
    # 7)  Completion test – we are at the final waypoint and yaw is correct
    # -----------------------------------------------------------------------
    done = False
    if _current_wp_idx == len(_WAYPOINTS) - 1:
        # We are heading for the final point (goal).  When we get within the
        # position tolerance we will switch to pure yaw alignment on the next
        # iteration, which sets done = True.
        pass

    return v, w, done

# ========================= [END EDIT REGION] ===============================
```