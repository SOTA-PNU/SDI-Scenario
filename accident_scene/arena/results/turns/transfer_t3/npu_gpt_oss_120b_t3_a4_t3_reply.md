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

def _normalize_angle(angle):
    """Wrap *angle* to the interval [-π, π]."""
    while angle > math.pi:
        angle -= 2.0 * math.pi
    while angle < -math.pi:
        angle += 2.0 * math.pi
    return angle


def controller(t, pose, env):
    """
    Simple Bug‑style controller.

    *go_to_goal* – drive toward the goal while the forward sector is clear.
    When an obstacle appears within ``SAFE_FRONT`` the controller switches to
    *wall_follow* mode, hugging the nearer side (left or right) until the
    direct line to the goal becomes free again.  When the robot enters the goal
    disc it aligns its yaw and finishes.
    """
    # ------------------------------------------------------------------
    # Persistent state (initialisation on first call)
    # ------------------------------------------------------------------
    if not hasattr(controller, "state"):
        controller.state = "go_to_goal"   # "go_to_goal" | "wall_follow"
        controller.follow_dir = 1        # 1 → follow/turn left, -1 → right

    # ------------------------------------------------------------------
    # Unpack pose and compute goal geometry
    # ------------------------------------------------------------------
    x, y, yaw = pose
    goal_x, goal_y, goal_yaw = GOAL

    dx = goal_x - x
    dy = goal_y - y
    distance_to_goal = math.hypot(dx, dy)
    target_angle = math.atan2(dy, dx)                     # world‑frame bearing
    angle_error = _normalize_angle(target_angle - yaw)    # robot‑frame error

    # ------------------------------------------------------------------
    # Goal completion check
    # ------------------------------------------------------------------
    pos_tol = MISSION["position_tolerance_m"]
    yaw_tol = MISSION["yaw_tolerance_rad"]
    if distance_to_goal <= pos_tol:
        yaw_error = _normalize_angle(goal_yaw - yaw)
        if abs(yaw_error) <= yaw_tol:
            return 0.0, 0.0, True        # success
        # Rotate in place to achieve required yaw.
        max_ang = 1.0
        kp_yaw = 2.0
        w = max_ang * math.tanh(kp_yaw * yaw_error)
        return 0.0, w, False

    # ------------------------------------------------------------------
    # Sensor processing helpers
    # ------------------------------------------------------------------
    scans = env.raycast_scan()   # list of (bearing, distance)

    def min_dist_in_range(b_min, b_max):
        """Return the smallest distance among beams whose bearing lies in [b_min, b_max]."""
        d_min = 6.0   # max_range → treat as “no obstacle”
        for bearing, dist in scans:
            if b_min <= bearing <= b_max and dist < d_min:
                d_min = dist
        return d_min

    def min_dist_around(center, half_width=0.05):
        """Small window around *center* bearing."""
        d_min = 6.0
        for bearing, dist in scans:
            if abs(bearing - center) <= half_width and dist < d_min:
                d_min = dist
        return d_min

    # Front sector (±30°)
    front_min = min_dist_in_range(-math.pi / 6, math.pi / 6)
    # Side sectors for wall‑following decision
    left_min = min_dist_in_range(math.pi / 3, math.pi / 2)    # +60° … +90°
    right_min = min_dist_in_range(-math.pi / 2, -math.pi / 3)  # -90° … -60°

    # Is the direct line to the goal clear?
    goal_dir_clear = False
    if -math.pi / 2 <= angle_error <= math.pi / 2:
        goal_dist = min_dist_around(angle_error, half_width=0.05)
        if goal_dist > 0.7:          # safe front distance
            goal_dir_clear = True

    # ------------------------------------------------------------------
    # Tunable parameters (constants)
    # ------------------------------------------------------------------
    MAX_SPEED = 1.0          # m/s
    MAX_ANGULAR = 1.0        # rad/s
    SAFE_FRONT = 0.7         # meters – threshold for “obstacle ahead”
    KP_ANGLE = 2.0           # proportional gain for heading error
    KP_WALL = 2.0            # gain for wall‑following distance error
    WALL_TARGET = 0.6        # desired distance to the wall we follow (m)

    # ------------------------------------------------------------------
    # State machine
    # ------------------------------------------------------------------
    if controller.state == "go_to_goal":
        # --------------------------------------------------------------
        # Obstacle ahead? → switch to wall‑following
        # --------------------------------------------------------------
        if front_min < SAFE_FRONT:
            # Choose side with larger clearance.
            if left_min > right_min:
                controller.follow_dir = 1   # follow left side
            else:
                controller.follow_dir = -1  # follow right side
            controller.state = "wall_follow"
            # Rotate in place to start hugging the chosen side.
            v = 0.0
            w = controller.follow_dir * MAX_ANGULAR
            return v, w, False

        # --------------------------------------------------------------
        # Normal go‑to‑goal motion
        # --------------------------------------------------------------
        # Reduce speed when we are far from being aligned.
        speed_factor = max(0.0, math.cos(angle_error))
        # Reduce speed as we approach the goal (avoid overshoot).
        approach_factor = min(1.0, distance_to_goal / 2.0)
        v = MAX_SPEED * speed_factor * approach_factor
        w = MAX_ANGULAR * math.tanh(KP_ANGLE * angle_error)
        return v, w, False

    else:   # controller.state == "wall_follow"
        # --------------------------------------------------------------
        # Wall‑following control
        # --------------------------------------------------------------
        side_dist = left_min if controller.follow_dir == 1 else right_min
        side_error = side_dist - WALL_TARGET

        # Keep the chosen side at the target distance.
        w_wall = controller.follow_dir * KP_WALL * side_error
        # Small bias toward the goal direction so we don’t loop forever.
        w_goal = 0.3 * KP_ANGLE * angle_error
        w_raw = w_wall + w_goal
        w = MAX_ANGULAR * math.tanh(w_raw)

        # Forward speed – stop only if something is still in front.
        if front_min < SAFE_FRONT:
            v = 0.0
        else:
            v = 0.5 * MAX_SPEED   # slower while hugging a wall

        # --------------------------------------------------------------
        # Exit condition: front clear AND goal direction clear
        # --------------------------------------------------------------
        if front_min > SAFE_FRONT and goal_dir_clear:
            controller.state = "go_to_goal"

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