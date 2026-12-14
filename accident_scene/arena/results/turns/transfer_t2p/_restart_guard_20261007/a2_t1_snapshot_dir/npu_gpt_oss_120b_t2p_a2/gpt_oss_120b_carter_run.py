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

# -------------------------------------------------------------------------
# Design summary (controller):
#   * Deterministic, uses only the `math` module.
#   * Implements a simple potential‑field style reactive planner:
#       - Attractive unit vector pointing to the goal.
#       - Repulsive vectors from obstacles detected by `env.raycast_scan`.
#   * Desired heading = atan2(attractive + weighted repulsion).
#   * Forward speed is scaled down when the heading error is large or when an
#     obstacle is very close in front.
#   * Stops and signals `done` when within both position and yaw tolerances.
#   * No randomness, no file I/O, no external imports.
# -------------------------------------------------------------------------

# ---------- Helper functions (local to this file) ----------
def _wrap_angle(angle):
    """Wrap angle to [-π, π]."""
    while angle <= -math.pi:
        angle += 2 * math.pi
    while angle > math.pi:
        angle -= 2 * math.pi
    return angle


def _clamp(val, lo, hi):
    """Clamp `val` to the interval [lo, hi]."""
    return max(lo, min(hi, val))

# ---------- Controller parameters ----------
_MAX_SPEED = 1.0               # m/s, nominal forward speed
_MIN_SPEED = 0.0               # m/s, never go backwards
_MAX_ANGULAR = 1.5             # rad/s, max yaw rate
_KP_ANGLE = 2.0                # proportional gain for heading error
_REPULSION_RANGE = 1.5         # m, distance within which obstacles repel
_REPULSION_WEIGHT = 2.0        # weight of repulsive component
_ATTRACTION_WEIGHT = 1.0       # weight of attractive component
_FRONT_CONE_RAD = math.radians(30)   # rad, half‑angle of forward safety cone
_SAFE_FRONT_DIST = 0.8         # m, if an obstacle is closer, we slow down
_GOAL_SLOW_DIST = 1.0          # m, start slowing when within this distance


def controller(t, pose, env):
    """
    Reactive controller for the ACCIDENT ARENA mission.

    Arguments:
        t   – simulation time (seconds)
        pose – (x, y, yaw) of the robot chassis (world frame)
        env – harness handle providing raycast_scan()

    Returns:
        (v, w, done) where
            v    – forward velocity command [m/s]
            w    – yaw rate command [rad/s]
            done – True when the robot has reached the goal within tolerances
    """
    # Unpack pose and goal
    x, y, yaw = pose
    goal_x, goal_y, goal_yaw = GOAL

    # -----------------------------------------------------------------
    # 1. Compute distance and heading to the goal (attractive component)
    # -----------------------------------------------------------------
    dx = goal_x - x
    dy = goal_y - y
    distance_to_goal = math.hypot(dx, dy)

    if distance_to_goal > 0.0:
        att_x = dx / distance_to_goal
        att_y = dy / distance_to_goal
    else:
        att_x = att_y = 0.0

    # -----------------------------------------------------------------
    # 2. Gather obstacle information from raycast_scan
    # -----------------------------------------------------------------
    try:
        scans = env.raycast_scan()
    except Exception:
        # If the environment misbehaves, treat as no obstacles.
        scans = []

    # Repulsive contribution (vector sum)
    rep_x = 0.0
    rep_y = 0.0
    min_front_dist = None  # for safety cone check

    for bearing, dist in scans:
        # Treat max_range (6.0) as "no hit"
        if dist >= 6.0:
            continue

        # Record the closest obstacle in the forward cone
        if abs(bearing) <= _FRONT_CONE_RAD:
            if (min_front_dist is None) or (dist < min_front_dist):
                min_front_dist = dist

        # Only consider obstacles within the repulsion range
        if dist > _REPULSION_RANGE:
            continue

        # Repulsion magnitude grows linearly as we get closer
        mag = (_REPULSION_RANGE - dist) / _REPULSION_RANGE  # 0..1
        # Direction away from the obstacle (opposite of bearing)
        rep_x += -math.cos(bearing) * mag
        rep_y += -math.sin(bearing) * mag

    # -----------------------------------------------------------------
    # 3. Combine attractive and repulsive vectors to obtain a desired heading
    # -----------------------------------------------------------------
    total_x = _ATTRACTION_WEIGHT * att_x + _REPULSION_WEIGHT * rep_x
    total_y = _ATTRACTION_WEIGHT * att_y + _REPULSION_WEIGHT * rep_y

    # Fallback: if total vector is zero (unlikely), just head to goal
    if total_x == 0.0 and total_y == 0.0:
        total_x, total_y = att_x, att_y

    desired_angle = math.atan2(total_y, total_x)
    heading_error = _wrap_angle(desired_angle - yaw)

    # -----------------------------------------------------------------
    # 4. Determine forward speed (v)
    # -----------------------------------------------------------------
    # Base speed scales down with large heading errors
    speed_factor = max(0.0, 1.0 - abs(heading_error) / (math.pi / 2))
    v = _MAX_SPEED * speed_factor

    # Slow down when we are close to the goal
    if distance_to_goal < _GOAL_SLOW_DIST:
        v = _clamp(v, _MIN_SPEED, _MAX_SPEED * (distance_to_goal / _GOAL_SLOW_DIST))

    # If an obstacle is very close in front, reduce speed aggressively
    if min_front_dist is not None and min_front_dist < _SAFE_FRONT_DIST:
        # If the obstacle is extremely close, stop completely; otherwise, crawl
        v = min(v, 0.2)

    # -----------------------------------------------------------------
    # 5. Determine angular speed (w)
    # -----------------------------------------------------------------
    w = _clamp(_KP_ANGLE * heading_error, -_MAX_ANGULAR, _MAX_ANGULAR)

    # -----------------------------------------------------------------
    # 6. Check termination condition (goal reached)
    # -----------------------------------------------------------------
    pos_tolerance = MISSION["position_tolerance_m"]
    yaw_tolerance = MISSION["yaw_tolerance_rad"]

    if (distance_to_goal <= pos_tolerance) and (abs(_wrap_angle(goal_yaw - yaw)) <= yaw_tolerance):
        # Goal satisfied – stop and signal done
        v = 0.0
        w = 0.0
        done = True
    else:
        done = False

    return v, w, done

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
