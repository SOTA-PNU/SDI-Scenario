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
    pose  (x, y, yaw) ground‑truth world pose of the chassis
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
    """Wrap angle to [-π, π]."""
    while a > math.pi:
        a -= 2.0 * math.pi
    while a < -math.pi:
        a += 2.0 * math.pi
    return a


def controller(t, pose, env):
    """
    Potential‑field controller with stronger repulsion and a simple stop‑ahead.

    * Attractive force pulls toward the goal.
    * Repulsive force pushes away from any obstacle inside REPEL_RANGE.
    * If an obstacle is directly ahead closer than STOP_DIST, forward motion is
      halted and the robot turns away at maximum angular speed.
    * Success is reported when both position and yaw are within the tolerances.
    """
    # ------------------------------------------------------------------
    # Parameters (tuned for safety & progress)
    # ------------------------------------------------------------------
    MAX_SPEED = 1.0               # m/s
    MAX_ANG_SPEED = 1.0           # rad/s
    K_ATT = 1.2                   # attractive gain
    K_REP = 1.5                   # repulsive gain (stronger)
    REPEL_RANGE = 3.0             # start repelling when obstacle < this (m)
    STOP_DIST = 0.5               # stop forward if obstacle < this (m)
    FORWARD_CONE = math.radians(25)   # +/- cone for stop‑ahead check
    Kp_ang = 1.5                  # proportional gain for heading error
    # ------------------------------------------------------------------

    x, y, yaw = pose
    goal_x, goal_y, goal_yaw = GOAL

    # ---------- Goal test ------------------------------------------------
    dx = goal_x - x
    dy = goal_y - y
    dist_to_goal = math.hypot(dx, dy)
    yaw_err_to_goal = _wrap_angle(goal_yaw - yaw)

    if (dist_to_goal <= MISSION["position_tolerance_m"] and
            abs(yaw_err_to_goal) <= MISSION["yaw_tolerance_rad"]):
        return 0.0, 0.0, True

    # ---------- Attractive force (world → robot frame) --------------------
    # Vector to goal in world frame
    vec_wx = dx
    vec_wy = dy
    # Rotate into robot frame (negative yaw)
    cos_y = math.cos(-yaw)
    sin_y = math.sin(-yaw)
    att_rx = cos_y * vec_wx - sin_y * vec_wy
    att_ry = sin_y * vec_wx + cos_y * vec_wy
    # Normalise and apply gain
    att_norm = math.hypot(att_rx, att_ry) + 1e-6
    att_fx = (att_rx / att_norm) * K_ATT
    att_fy = (att_ry / att_norm) * K_ATT

    # ---------- Repulsive force from laser scan -------------------------
    scan = env.raycast_scan()
    rep_fx = 0.0
    rep_fy = 0.0
    closest_forward = None
    bearing_of_closest = 0.0

    for bearing, dist in scan:
        # Stop‑ahead candidate
        if abs(bearing) <= FORWARD_CONE:
            if (closest_forward is None) or (dist < closest_forward):
                closest_forward = dist
                bearing_of_closest = bearing

        # Repulsion within REPEL_RANGE
        if dist < REPEL_RANGE:
            # Linear fall‑off repulsion magnitude
            mag = K_REP * (REPEL_RANGE - dist) / REPEL_RANGE
            # Direction opposite to obstacle (bearing points to obstacle)
            rep_fx += -mag * math.cos(bearing)
            rep_fy += -mag * math.sin(bearing)

    # ---------- Combine forces -------------------------------------------
    fx = att_fx + rep_fx
    fy = att_fy + rep_fy

    # Desired heading in robot frame = direction of total force
    desired_heading = math.atan2(fy, fx)          # 0 is straight ahead
    heading_error = _wrap_angle(desired_heading)  # robot heading = 0 in its own frame

    # Angular command – proportional, clamped
    w = max(-MAX_ANG_SPEED,
            min(MAX_ANG_SPEED, Kp_ang * heading_error))

    # Forward speed – reduced when a large turn is required
    speed_factor = max(0.0, 1.0 - min(1.0, abs(heading_error) / (math.pi / 2)))
    v = MAX_SPEED * speed_factor

    # ---------- Stop‑ahead safety ----------------------------------------
    if closest_forward is not None and closest_forward < STOP_DIST:
        v = 0.0
        # Turn away from the nearest forward obstacle at max angular speed
        turn_dir = -1.0 if bearing_of_closest > 0 else 1.0
        w = turn_dir * MAX_ANG_SPEED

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
```