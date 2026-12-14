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
        a -= 2.0 * math.pi
    while a < -math.pi:
        a += 2.0 * math.pi
    return a


def controller(t, pose, env):
    """
    Goal-directed proportional controller with very conservative obstacle avoidance.

    Strategy
    --------
    * Drive toward the goal while correcting heading error.
    * Scan the 180-degree fan (61 beams).  Look at three sectors:
        - forward (|bearing| <= 30 degrees)
        - left  (0 < bearing <= 90 degrees)
        - right (-90 <= bearing < 0 degrees)
    * If something is too close in front, stop forward motion and turn toward the
      side that offers more clearance.
    * When the path ahead is clear but an obstacle is within a larger safety
      margin, reduce speed proportionally.
    * Finish when both position and yaw are within the tolerances.
    """
    # ------------------------------------------------------------------
    # Tunable parameters (chosen to be safe for the given arena)
    # ------------------------------------------------------------------
    MAX_SPEED = 1.0               # m/s
    MAX_ANG_SPEED = 1.0           # rad/s
    Kp_ang = 1.5                  # proportional gain for heading error
    SAFE_DIST = 1.5               # start slowing down when an obstacle is this close
    STOP_DIST = 0.8               # stop forward motion if an obstacle is closer than this
    FORWARD_CONE = math.radians(30)   # +/-30 degrees considered "forward"
    SIDE_CONE = math.radians(90)      # side sector up to +/-90 degrees
    # ------------------------------------------------------------------

    x, y, yaw = pose
    goal_x, goal_y, goal_yaw = GOAL

    # ----- Goal check -------------------------------------------------
    dx = goal_x - x
    dy = goal_y - y
    dist_to_goal = math.hypot(dx, dy)
    yaw_error = _wrap_angle(goal_yaw - yaw)

    if (dist_to_goal <= MISSION["position_tolerance_m"] and
            abs(yaw_error) <= MISSION["yaw_tolerance_rad"]):
        # Goal reached - stop and signal success
        return 0.0, 0.0, True

    # ----- Desired heading --------------------------------------------
    desired_heading = math.atan2(dy, dx)
    heading_error = _wrap_angle(desired_heading - yaw)

    # Base angular command (proportional to heading error)
    w = max(-MAX_ANG_SPEED,
            min(MAX_ANG_SPEED, Kp_ang * heading_error))

    # Base forward speed - reduced when we need to turn sharply
    speed_factor = max(0.0, 1.0 - min(1.0, abs(heading_error) / (math.pi / 2)))
    v = MAX_SPEED * speed_factor

    # ----- Obstacle avoidance -----------------------------------------
    scan = env.raycast_scan()          # list of (bearing, distance)

    # Find closest obstacle in each sector
    min_fwd_dist = None
    min_fwd_bearing = None
    min_left_dist = None
    min_right_dist = None

    for bearing, dist in scan:
        # bearing already relative to current heading, in radians
        if abs(bearing) <= FORWARD_CONE:
            if min_fwd_dist is None or dist < min_fwd_dist:
                min_fwd_dist = dist
                min_fwd_bearing = bearing
        elif 0.0 < bearing <= SIDE_CONE:          # left side
            if min_left_dist is None or dist < min_left_dist:
                min_left_dist = dist
        elif -SIDE_CONE <= bearing < 0.0:         # right side
            if min_right_dist is None or dist < min_right_dist:
                min_right_dist = dist

    # React to a very close obstacle in front
    if min_fwd_dist is not None and min_fwd_dist < STOP_DIST:
        v = 0.0
        # Turn away from the obstacle: if it is on the left (bearing>0) turn right, else turn left
        turn_dir = -1.0 if min_fwd_bearing > 0 else 1.0
        w = turn_dir * MAX_ANG_SPEED
        return v, w, False

    # If something is within the safety margin, slow down and bias turn to the
    # side with more clearance.
    if min_fwd_dist is not None and min_fwd_dist < SAFE_DIST:
        # Linear slowdown: the closer the obstacle, the slower we go.
        v *= max(0.0, (min_fwd_dist - STOP_DIST) / (SAFE_DIST - STOP_DIST))

        # Choose turning direction based on side clearance.
        # If we have no measurement on one side we treat it as blocked.
        left_clear = min_left_dist if min_left_dist is not None else 0.0
        right_clear = min_right_dist if min_right_dist is not None else 0.0

        # Prefer the side with larger distance (more free space)
        if left_clear > right_clear:
            w = max(-MAX_ANG_SPEED, min(MAX_ANG_SPEED, Kp_ang * (math.pi / 2)))
        elif right_clear > left_clear:
            w = max(-MAX_ANG_SPEED, min(MAX_ANG_SPEED, Kp_ang * (-math.pi / 2)))
        # If both sides are equally clear we keep the heading-error-driven w.

    # ------------------------------------------------------------------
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