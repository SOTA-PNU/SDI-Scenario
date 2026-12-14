```python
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
    Deterministic potential‑field controller.

    * Attractive force points to the goal.
    * Repulsive force is generated from any laser hit inside `rep_range`.
    * The resulting vector determines a heading, which is tracked with a
      proportional angular controller.
    * Forward speed is reduced when the heading error is large or when an
      obstacle is close.
    """
    # ------------------------------------------------------------------ #
    # unpack current pose
    x, y, yaw = pose

    # ------------------------------------------------------------------ #
    # goal vector
    goal_x, goal_y, goal_yaw = GOAL
    dx = goal_x - x
    dy = goal_y - y
    dist_to_goal = math.hypot(dx, dy)

    # ------------------------------------------------------------------ #
    # check termination condition
    pos_tol = MISSION["position_tolerance_m"]
    yaw_tol = MISSION["yaw_tolerance_rad"]
    at_pos = dist_to_goal <= pos_tol
    yaw_err_to_goal = _wrap_angle(goal_yaw - yaw)
    at_yaw = abs(yaw_err_to_goal) <= yaw_tol
    if at_pos and at_yaw:
        return 0.0, 0.0, True

    # ------------------------------------------------------------------ #
    # attractive unit vector
    if dist_to_goal > 0:
        att_x = dx / dist_to_goal
        att_y = dy / dist_to_goal
    else:
        att_x = att_y = 0.0

    # ------------------------------------------------------------------ #
    # repulsive contribution from laser scan
    scan = env.raycast_scan()
    rep_range = 2.0          # start repelling inside this radius (m)
    rep_x, rep_y = 0.0, 0.0
    min_obstacle_dist = rep_range

    for bearing, dist in scan:
        if dist >= rep_range:
            continue
        # keep the closest distance for speed scaling
        if dist < min_obstacle_dist:
            min_obstacle_dist = dist
        # linear weight: stronger when nearer
        w = (rep_range - dist) / rep_range
        # direction away from obstacle (bearing + pi)
        away = bearing + math.pi
        rep_x += w * math.cos(away)
        rep_y += w * math.sin(away)

    # ------------------------------------------------------------------ #
    # combine attractive and repulsive vectors
    # If we have any repulsive component, blend it heavily; otherwise use pure attraction.
    if rep_x != 0.0 or rep_y != 0.0:
        # Normalise repulsive vector
        rep_norm = math.hypot(rep_x, rep_y)
        rep_x /= rep_norm
        rep_y /= rep_norm
        # Blend factor (0 = pure attract, 1 = pure repel). 0.7 gives strong avoidance.
        blend = 0.7
        dir_x = (1 - blend) * att_x + blend * rep_x
        dir_y = (1 - blend) * att_y + blend * rep_y
    else:
        dir_x, dir_y = att_x, att_y

    # Desired heading from combined direction
    desired_yaw = math.atan2(dir_y, dir_x)

    # ------------------------------------------------------------------ #
    # angular control (P controller)
    yaw_error = _wrap_angle(desired_yaw - yaw)
    kp_ang = 2.0               # gain
    max_ang = 1.5              # rad/s
    angular = kp_ang * yaw_error
    angular = max(-max_ang, min(max_ang, angular))

    # ------------------------------------------------------------------ #
    # speed control
    max_speed = 1.0            # m/s

    # Reduce speed when heading error is large
    speed = max_speed * (1.0 - min(1.0, abs(yaw_error) / (math.pi / 2)))

    # Slow down when close to the goal (to allow fine alignment)
    if dist_to_goal < 2.0:
        speed *= dist_to_goal / 2.0

    # Additional slowdown if an obstacle is very close
    critical = 0.6            # meters
    if min_obstacle_dist < critical:
        # stop completely if we would otherwise intersect the obstacle
        speed = 0.0
    elif min_obstacle_dist < rep_range:
        speed *= min_obstacle_dist / rep_range

    speed = max(0.0, speed)    # safety clamp

    # ------------------------------------------------------------------ #
    return speed, angular, False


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
```