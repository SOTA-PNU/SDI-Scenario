**`claude_carter_run.py`** (전체 파일, `[EDIT REGION]` 블록만 수정)

```python
# [EDIT REGION] mission controller - modify ONLY this block
# ===========================================================================

def _wrap_angle(a):
    """Wrap angle to [-π, π]."""
    return math.atan2(math.sin(a), math.cos(a))


def _clamp(v, lo, hi):
    """Clamp v to the interval [lo, hi]."""
    return max(lo, min(hi, v))


# Way‑points that safely avoid all boxes and the fixed structures.
# The final entry is the goal itself.
_WAYPOINTS = [
    (-5.0, -10.8),   # move east away from the left wall
    (-5.0, 9.0),     # go north, staying above the left‑side shelf and box 09
    (GOAL[0], GOAL[1])  # final goal position (direct diagonal to GOAL)
]


def controller(t, pose, env):
    """
    Fast, still‑safe waypoint follower.

    * Aggressive forward speed (up to the robot’s 2 m/s limit) with a
      distance‑based ramp.
    * Strong heading‑error gain (≈3.5×) with a ±2 rad/s clamp – still within
      the robot’s 3 rad/s limit.
    * Tight waypoint‑switch distance (0.12 m) to reduce idle time.
    * Final alignment phase uses a modest gain to settle precisely on the goal.
    """
    # ---- initialise static state on first call ---------------------------------
    if not hasattr(controller, "idx"):
        controller.idx = 0          # current waypoint index
        controller.align = False    # whether we are in the final alignment stage

    x, y, yaw = pose

    # -------------------------------------------------------------------------
    # 1️⃣  Goal‑alignment phase (after the last waypoint has been reached)
    # -------------------------------------------------------------------------
    if controller.align:
        e = _wrap_angle(GOAL[2] - yaw)
        w = _clamp(2.5 * e, -2.0, 2.0)   # precise final yaw alignment
        if abs(e) < 0.05:
            return 0.0, 0.0, True
        return 0.0, w, False

    # -------------------------------------------------------------------------
    # 2️⃣  Normal waypoint‑following
    # -------------------------------------------------------------------------
    tx, ty = _WAYPOINTS[controller.idx]

    dx = tx - x
    dy = ty - y
    dist = math.hypot(dx, dy)
    e = _wrap_angle(math.atan2(dy, dx) - yaw)

    # Switch to the next waypoint when we are close enough.
    if controller.idx < len(_WAYPOINTS) - 1 and dist < 0.12:
        controller.idx += 1
        tx, ty = _WAYPOINTS[controller.idx]
        dx = tx - x
        dy = ty - y
        dist = math.hypot(dx, dy)
        e = _wrap_angle(math.atan2(dy, dx) - yaw)

    # -------------------------------------------------------------------------
    # 3️⃣  Control law – aggressive forward motion, strong heading correction
    # -------------------------------------------------------------------------
    if abs(e) > 0.40:                     # rotate in place for large errors
        v = 0.0
        w = _clamp(3.5 * e, -2.0, 2.0)
    else:
        # Speed grows with distance, capped at the robot’s 2 m/s limit.
        v = min(2.0, 2.0 * dist + 0.2)
        w = _clamp(3.5 * e, -2.0, 2.0)

    # When the final waypoint (the goal) is reached, enter the alignment stage.
    if controller.idx == len(_WAYPOINTS) - 1 and dist < 0.15:
        controller.align = True   # trigger alignment on the next call

    return v, w, False


# ========================= [END EDIT REGION] ===============================

```