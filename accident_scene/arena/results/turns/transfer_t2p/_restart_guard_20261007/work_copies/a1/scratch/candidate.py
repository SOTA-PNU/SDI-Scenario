"""Mission runner - ACCIDENT ARENA (levels_zero2level-style base).

The givens are in the MISSION table below (from
accident_scene/arena/nova_carter_warehouse_arena.yaml): the whole warehouse is
the arena; the robot starts in one corner at START and must reach GOAL in the
opposite corner; static boxes stand in between.

PASS criteria are evaluated by the fixed harness (levels/common/carter_env.py):
  reached_goal      final distance <= position tolerance
                    (and |yaw error| <= yaw tolerance when it is set)
  no_collision      zero chassis contact events (when collision is scored)
  max_time_to_goal  first entry into the goal disc within the bound (when set)
  timeout_s         sim-time budget

ROBOT API available to the controller:
  controller(t, pose, env) is called once per 1/60 s sim step and must
  return (v, w, done):
    t     sim seconds since mission start
    pose  (x, y, yaw) ground-truth world pose of the chassis
    env   harness handle: env.raycast_scan(n_beams=61, fov_deg=180.0,
          z=0.35, max_range=6.0) -> [(bearing_rel_to_heading, distance_m),
          ...] - a planar PhysX ray fan around the current heading;
          distance == max_range means nothing hit on that bearing
    v     forward velocity command [m/s] on /cmd_vel
    w     yaw rate command [rad/s] on /cmd_vel
    done  True ends the mission (harness then stops the robot and evaluates)

The ONLY part meant to be modified is the block marked [EDIT REGION].  It
starts as the levels_zero2level default - no control code, the robot never
moves.  Everything outside it is fixed plumbing.
"""

import math  # noqa: F401  (available to the controller)
import os
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parents[1] / "levels" / "common"))
sys.path.insert(0, str(HERE))
from arena_harness import (  # noqa: E402
    ArenaHarness,
    apply_record_quality,
    follow_camera,
    recording,
    setup_topdown_camera,
)

VARIANT = Path(__file__).stem.replace("_carter_run", "")  # "base" | <model name>
OUT = str(HERE / "results")

# scenario givens (from accident_scene/arena/nova_carter_warehouse_arena.yaml - not part of the answer)
# boxes: x, y = centre; width along X, depth along Y; resting on the floor
MISSION = dict(start_xy_yaw=(-9.0, -10.8, 1.0138),
               goal_xy_yaw=(8.0, 16.5, 1.0138), timeout_s=120.0,
               position_tolerance_m=0.75, yaw_tolerance_rad=0.26,
               max_time_to_goal_s=None, check_collision=True,
               boxes=[
                   {"x": -6.96, "y": -6.77, "width": 1.0, "depth": 1.0, "height": 1.0},  # 00
                   {"x": -2.35, "y": -2.57, "width": 1.0, "depth": 1.0, "height": 1.0},  # 01
                   {"x": -2.29, "y": 0.92, "width": 1.0, "depth": 1.0, "height": 1.0},  # 02
                   {"x": 0.5, "y": 4.2, "width": 5.0, "depth": 0.8, "height": 1.0},  # 03
                   {"x": 2.5, "y": 3.0, "width": 1.0, "depth": 1.6, "height": 0.25},  # 04
                   {"x": 3.9, "y": 4.2, "width": 1.8, "depth": 0.8, "height": 0.2},  # 05
                   {"x": 7.625, "y": 13.4, "width": 3.25, "depth": 1.0, "height": 0.18},  # 06
                   {"x": 1.8, "y": 9.0, "width": 1.0, "depth": 1.0, "height": 1.0},  # 07
                   {"x": 3.4, "y": 13.0, "width": 1.0, "depth": 1.0, "height": 1.0},  # 08
                   {"x": -4.5, "y": 7.5, "width": 1.2, "depth": 1.0, "height": 1.0},  # 09
                   {"x": -1.5, "y": 11.5, "width": 1.0, "depth": 1.2, "height": 1.0},  # 10
                   {"x": 3.0, "y": -7.6, "width": 1.2, "depth": 1.0, "height": 1.0},  # 11
                   {"x": 6.6, "y": -9.4, "width": 1.0, "depth": 1.0, "height": 1.0},  # 12
                   {"x": 0.2, "y": -9.6, "width": 1.2, "depth": 0.8, "height": 0.2},  # 13
               ])
START = MISSION["start_xy_yaw"]  # (x, y, yaw) - available to the controller
GOAL = MISSION["goal_xy_yaw"]    # (x, y, yaw) - available to the controller

# [EDIT REGION] mission controller - modify ONLY this block
import math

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
    scan = env.raycast_scan()
    if not isinstance(scan, list):
        scan = []   # defensive: treat malformed data as empty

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

# ========================= [END EDIT REGION] ===============================

h = ArenaHarness(level="accident_arena", variant=VARIANT, out_dir=OUT, **MISSION).boot()

# visualization only (CARTER_RECORD=1): path tracer + an arena camera
ctrl = controller
if recording():
    apply_record_quality()
    if os.environ.get("CARTER_RECORD_VIEW", "topdown") == "follow":
        ctrl = follow_camera(controller, h)
    else:
        # the walled interior incl. walls is ~20.0 m (x) by 30.6 m (y); north to the right
        setup_topdown_camera(h, center_xy=(-0.45, 2.85), view_w=36.4, view_h=20.5)

result = h.run_mission(ctrl, abort_after_collision_s=5.0)
h.close()
sys.exit(0 if result["verdict"] == "pass" else 1)
