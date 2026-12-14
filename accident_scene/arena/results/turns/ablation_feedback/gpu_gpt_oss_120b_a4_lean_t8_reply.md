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
    """Wrap angle to the interval [-pi, pi]."""
    while a > math.pi:
        a -= 2.0 * math.pi
    while a < -math.pi:
        a += 2.0 * math.pi
    return a


def controller(t, pose, env):
    """
    Deterministic two‑stage wall‑hugging controller.

    Stage 1 ("north"): drive roughly north while staying close to the western wall.
    Stage 2 ("east"):  when the y‑coordinate is high enough, drive east toward the goal.
    The controller also performs a minimal front‑obstacle avoidance: if something
    is detected within SAFE_FRONT directly ahead, the robot rotates in place away
    from it until the front clears.
    The robot stops only when both position and yaw are inside the required tolerances.
    """
    # ------------------------------------------------------------------
    # Constants (ASCII only)
    # ------------------------------------------------------------------
    MAX_SPEED = 0.85          # m/s
    MAX_TURN = 1.2            # rad/s
    SAFE_FRONT = 1.5          # start avoidance when obstacle < this (m)
    CRITICAL_FRONT = 0.35     # emergency stop distance (m)
    X_TARGET_WALL = -9.0      # x position we try to keep while moving north
    Y_SWITCH = GOAL[1] - 2.0  # when y >= this we switch to eastward stage
    K_X = 0.6                 # correction gain for x error (north stage)
    K_Y = 0.6                 # correction gain for y error (east stage)
    K_HEADING = 2.0           # proportional gain for heading error
    TURN_PENALTY = 0.4        # bias toward straight‑ahead when picking free direction

    # ------------------------------------------------------------------
    # Persistent state initialization
    # ------------------------------------------------------------------
    if not hasattr(controller, "stage"):
        # stages: "north", "east"
        controller.stage = "north"

    # ------------------------------------------------------------------
    # Unpack pose and goal
    # ------------------------------------------------------------------
    x, y, yaw = pose
    gx, gy, gyaw = GOAL

    # ------------------------------------------------------------------
    # Termination test (must be evaluated before any motion)
    # ------------------------------------------------------------------
    dist_to_goal = math.hypot(gx - x, gy - y)
    if (dist_to_goal <= MISSION["position_tolerance_m"] and
            abs(_wrap_angle(gyaw - yaw)) <= MISSION["yaw_tolerance_rad"]):
        return 0.0, 0.0, True

    # ------------------------------------------------------------------
    # Simple front‑obstacle detection
    # ------------------------------------------------------------------
    scan = env.raycast_scan()               # [(rel_bearing, distance), ...]
    front_dist = 6.0
    min_dist = 6.0
    best_score = -float("inf")
    best_bearing = 0.0

    for rel_bearing, dist in scan:
        if dist >= 6.0:
            continue

        if dist < min_dist:
            min_dist = dist

        # Front sector (±15° ≈ 0.262 rad)
        if abs(rel_bearing) <= 0.262 and dist < front_dist:
            front_dist = dist

        # Score for the most open direction (prefer straight ahead)
        score = dist - TURN_PENALTY * abs(rel_bearing)
        if score > best_score:
            best_score = score
            best_bearing = rel_bearing

    # ------------------------------------------------------------------
    # If something is too close in front, rotate away in place.
    # ------------------------------------------------------------------
    if front_dist < SAFE_FRONT:
        # Turn opposite to the bearing of the closest front obstacle.
        turn = -math.copysign(MAX_TURN, best_bearing)
        speed = 0.0
        return speed, turn, False

    # ------------------------------------------------------------------
    # Stage logic: decide desired heading.
    # ------------------------------------------------------------------
    if controller.stage == "north":
        # Desired heading is north (pi/2) with a correction to stay near X_TARGET_WALL.
        heading_error = _wrap_angle(math.pi / 2 - yaw + K_X * (X_TARGET_WALL - x))
        if y >= Y_SWITCH:
            controller.stage = "east"
    else:  # "east"
        # Desired heading is east (0) with a correction to keep y near goal_y.
        heading_error = _wrap_angle(0.0 - yaw + K_Y * (gy - y))

    # ------------------------------------------------------------------
    # Turn command (proportional)
    # ------------------------------------------------------------------
    turn = K_HEADING * heading_error
    turn = max(-MAX_TURN, min(MAX_TURN, turn))

    # ------------------------------------------------------------------
    # Speed modulation
    # ------------------------------------------------------------------
    # Reduce speed when we need to turn sharply.
    turn_factor = max(0.0, 1.0 - abs(turn) / (math.pi / 2))

    # Reduce speed when an obstacle is relatively close (but not yet critical).
    obstacle_factor = min(1.0, min_dist / SAFE_FRONT)

    # Slow down when we are close to the final goal.
    goal_factor = 1.0
    if dist_to_goal < 3.0:
        goal_factor = dist_to_goal / 3.0

    speed = MAX_SPEED * turn_factor * obstacle_factor * goal_factor

    # Emergency stop if something is dangerously close directly ahead.
    if front_dist < CRITICAL_FRONT:
        speed = 0.0

    return speed, turn, False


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