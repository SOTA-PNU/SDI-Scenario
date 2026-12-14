**`gpt4_carter_run.py`**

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


def _wrap_angle(a: float) -> float:
    """Wrap angle to the interval [-π, π]."""
    while a > math.pi:
        a -= 2.0 * math.pi
    while a < -math.pi:
        a += 2.0 * math.pi
    return a


def _largest_gap(scan, min_dist):
    """
    Find the centre bearing of the largest contiguous gap whose
    measured distance is greater than *min_dist*.

    Returns the centre bearing (rad) of that gap.  If no gap satisfies the
    criterion, returns 0.0 (i.e. straight ahead).
    """
    # scan is a list of (bearing, distance) ordered from -fov/2 to +fov/2
    best_center = 0.0
    best_width = -1.0

    cur_start = None
    cur_end = None

    for bearing, dist in scan:
        free = dist > min_dist
        if free:
            if cur_start is None:          # start a new free segment
                cur_start = bearing
            cur_end = bearing               # extend current segment
        else:
            if cur_start is not None:       # close current segment
                width = cur_end - cur_start
                if width > best_width:
                    best_width = width
                    best_center = (cur_start + cur_end) / 2.0
                cur_start = None
                cur_end = None

    # handle case where the last segment reaches the end of the scan
    if cur_start is not None:
        width = cur_end - cur_start
        if width > best_width:
            best_center = (cur_start + cur_end) / 2.0

    return best_center


def controller(t, pose, env):
    """
    Reactive controller that:
      * drives toward the goal,
      * steers into the widest free gap detected by the 180° ray‑scan,
      * slows down when turning sharply or when an obstacle is very close,
      * stops and reports success when position and yaw are within the
        tolerances defined in MISSION.
    """
    # ----------------------------------------------------------------------
    # Tunable parameters
    # ----------------------------------------------------------------------
    MAX_SPEED = 0.8                # m/s
    MAX_ANG = 1.0                  # rad/s
    Kp_speed = 0.6                 # linear gain
    Kp_ang = 1.2                   # heading gain
    SAFE_DIST = 0.8                # distance considered “dangerously close”
    GAP_MIN_DIST = 1.0             # minimum distance to consider a direction free
    GAP_WEIGHT = 0.4               # how much the gap influences the steering

    # ----------------------------------------------------------------------
    # Pose & goal
    # ----------------------------------------------------------------------
    x, y, yaw = pose
    gx, gy, gyaw = GOAL

    # Vector to goal
    dx = gx - x
    dy = gy - y
    dist_to_goal = math.hypot(dx, dy)
    bearing_to_goal = math.atan2(dy, dx)
    heading_error = _wrap_angle(bearing_to_goal - yaw)

    # ----------------------------------------------------------------------
    # Success test
    # ----------------------------------------------------------------------
    if (dist_to_goal <= MISSION["position_tolerance_m"] and
            abs(_wrap_angle(gyaw - yaw)) <= MISSION["yaw_tolerance_rad"]):
        return 0.0, 0.0, True

    # ----------------------------------------------------------------------
    # Sensor processing – find the largest free gap
    # ----------------------------------------------------------------------
    scan = env.raycast_scan()
    gap_center = _largest_gap(scan, GAP_MIN_DIST)

    # Blend goal heading with gap centre.
    # When we are far from the goal we trust the goal direction more,
    # when we are close we give the gap more influence.
    if dist_to_goal > 5.0:
        blended_error = heading_error
    else:
        blended_error = (1.0 - GAP_WEIGHT) * heading_error + GAP_WEIGHT * gap_center

    # ----------------------------------------------------------------------
    # Base speed (slow down when we need to turn a lot)
    # ----------------------------------------------------------------------
    speed = min(MAX_SPEED, Kp_speed * dist_to_goal)
    if abs(blended_error) > 0.5:          # need a big turn → halve speed
        speed *= 0.5

    # ----------------------------------------------------------------------
    # Angular command
    # ----------------------------------------------------------------------
    ang = Kp_ang * blended_error

    # ----------------------------------------------------------------------
    # Additional safety: if something is directly ahead very close, stop.
    # ----------------------------------------------------------------------
    front_blocked = any(
        abs(bearing) < 0.2 and dist < SAFE_DIST
        for bearing, dist in scan if dist < 6.0
    )
    if front_blocked:
        speed = 0.0

    # ----------------------------------------------------------------------
    # Clamp angular velocity
    # ----------------------------------------------------------------------
    if ang > MAX_ANG:
        ang = MAX_ANG
    elif ang < -MAX_ANG:
        ang = -MAX_ANG

    # ----------------------------------------------------------------------
    # Return command
    # ----------------------------------------------------------------------
    return speed, ang, False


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