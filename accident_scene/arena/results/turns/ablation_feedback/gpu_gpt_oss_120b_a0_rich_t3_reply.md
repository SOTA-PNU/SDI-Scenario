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

# Global FSM state (deterministic, no randomness)
_MODE = "go"          # "go" = head to goal, "avoid" = obstacle avoidance
_TURN_DIR = 0         # -1 = turn left, +1 = turn right (used in avoid mode)


def _wrap_angle(a):
    """Wrap angle to [-π, π)."""
    while a <= -math.pi:
        a += 2 * math.pi
    while a > math.pi:
        a -= 2 * math.pi
    return a


def _front_clear(scan, safe_dist=0.9, fov=0.5236):
    """
    Return True if the forward sector (±fov rad) is free farther than safe_dist.
    """
    for bearing, dist in scan:
        if -fov <= bearing <= fov and dist < safe_dist:
            return False
    return True


def _side_clearance(scan, side):
    """
    Compute the minimum distance on the given side.
    side = "left"  -> bearings between +30° and +90°
    side = "right" -> bearings between -90° and -30°
    Returns a large number if no reading in that sector.
    """
    min_d = float("inf")
    if side == "left":
        low, high = 0.5236, 1.5708   # 30° .. 90°
    else:
        low, high = -1.5708, -0.5236  # -90° .. -30°
    for bearing, dist in scan:
        if low <= bearing <= high and dist < min_d:
            min_d = dist
    return min_d


def controller(t, pose, env):
    """
    Simple deterministic controller:
      * drive toward the goal while the front is clear,
      * when something is too close ahead, turn to the side with more clearance,
      * slow down near the goal and when heading error is large,
      * stop and align yaw once inside the goal tolerance.
    """
    global _MODE, _TURN_DIR

    x, y, yaw = pose
    goal_x, goal_y, goal_yaw = GOAL

    # ------------------------------------------------------------------
    # 1) Goal check – if we are already inside the tolerance, just align.
    # ------------------------------------------------------------------
    dx = goal_x - x
    dy = goal_y - y
    dist_to_goal = math.hypot(dx, dy)

    if dist_to_goal <= MISSION["position_tolerance_m"]:
        # Align yaw to the goal orientation
        yaw_err = _wrap_angle(goal_yaw - yaw)
        if abs(yaw_err) <= MISSION["yaw_tolerance_rad"]:
            return 0.0, 0.0, True        # success
        # Rotate in place to correct yaw
        w = max(-0.8, min(0.8, 2.0 * yaw_err))
        return 0.0, w, False

    # ------------------------------------------------------------------
    # 2) Sensor reading
    # ------------------------------------------------------------------
    scan = env.raycast_scan()   # [(bearing, distance), ...]

    # ------------------------------------------------------------------
    # 3) State machine handling
    # ------------------------------------------------------------------
    # Parameters
    MAX_TURN = 0.9          # rad/s
    BASE_SPEED = 1.0        # m/s (will be scaled)
    SAFE_FRONT = 0.9        # meters – distance that we consider “clear enough”
    TURN_SPEED = 0.3        # slower speed while turning away

    # Detect imminent obstacle straight ahead (±30°)
    front_blocked = not _front_clear(scan, safe_dist=SAFE_FRONT, fov=0.5236)

    if _MODE == "go":
        if front_blocked:
            # Switch to avoidance mode, decide turning direction
            left_clear = _side_clearance(scan, "left")
            right_clear = _side_clearance(scan, "right")
            # Choose side with larger clearance; tie -> turn left
            if left_clear >= right_clear:
                _TURN_DIR = -1   # turn left
            else:
                _TURN_DIR = 1    # turn right
            _MODE = "avoid"
        else:
            # Normal go‑to‑goal behaviour
            # Desired heading (world) -> bearing relative to current yaw
            desired_yaw = math.atan2(dy, dx)
            yaw_err = _wrap_angle(desired_yaw - yaw)

            # Proportional turn, limited
            w = max(-MAX_TURN, min(MAX_TURN, 1.5 * yaw_err))

            # Speed scaling:
            #   - slower when heading error large,
            #   - slower when we are close to the goal (to improve precision)
            err_factor = max(0.2, 1.0 - min(1.0, abs(yaw_err) / (math.pi / 2)))
            goal_factor = 0.5 if dist_to_goal < 2.0 else 1.0
            v = BASE_SPEED * err_factor * goal_factor
            return v, w, False

    # ------------------------------------------------------------------
    # Avoidance mode
    # ------------------------------------------------------------------
    # Keep turning until the forward sector becomes clear again
    if _front_clear(scan, safe_dist=SAFE_FRONT, fov=0.5236):
        # Front is clear → resume goal seeking
        _MODE = "go"
        _TURN_DIR = 0
        # Continue with go‑to‑goal on the next tick
        return controller(t, pose, env)

    # Still blocked → keep turning in the chosen direction
    w = _TURN_DIR * MAX_TURN
    v = TURN_SPEED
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