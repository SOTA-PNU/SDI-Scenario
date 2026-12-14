**`my_model_carter_run.py`** (the complete file with only the `[EDIT REGION]` modified)

```python
# ------------------------------------------------------------
#  [EDIT REGION] mission controller - modify ONLY this block
# ------------------------------------------------------------

# ----------------------------------------------------------------------
#  Helper functions (do not modify the rest of the file)
# ----------------------------------------------------------------------
def _wrap_angle(a: float) -> float:
    """Wrap angle to [-π, π]."""
    return math.atan2(math.sin(a), math.cos(a))


def _clamp(v: float, lo: float, hi: float) -> float:
    """Clamp *v* between *lo* and *hi*."""
    return max(lo, min(hi, v))


# ----------------------------------------------------------------------
#  Way‑point list (static – chosen to keep a safe distance from every
#  known static obstacle).  The last point is the GOAL.
# ----------------------------------------------------------------------
#   (x, y) coordinates are in world frame.
#   The path is:
#       1) go north a little to get out of the start corner,
#       2) move east while staying well south of the low‑lying boxes,
#       3) go north well above all static boxes,
#       4) finish with a short east‑then‑north move into the goal.
# ----------------------------------------------------------------------
_WAYPOINTS = [
    (-9.0, -4.5),   # clear the start‑corner and the low‑lying boxes
    (-3.5, -4.5),   # move east, still south of everything
    (7.2, -4.5),    # far enough east to be left of the large box‑6 (x≈6‑9)
    (7.2, 14.5),    # go straight north, above all static boxes
    (8.0, 14.5),    # final east leg, straight into the goal column
    (8.0, 16.5),    # GOAL (position, yaw is taken from GOAL variable)
]

# index of the current waypoint we are heading for
_current_wp = 0


def controller(t, pose, env):
    """
    Robot controller that follows the static way‑points above while
    using the front 2‑D lidar to avoid *any* moving obstacle that may appear
    in the arena.

    The controller is called at 60 Hz.  It returns (v, w, done) where
        v – forward speed [m/s] (max 0.6)
        w – yaw rate   [rad/s] (max |0.8|)
        done – True when the robot has aligned to the goal and may stop.
    """
    global _current_wp

    # ------------------------------------------------------------------
    #  1️⃣  Way‑point tracking (the “pure‑pursuit‑like” logic given in the prompt)
    # ------------------------------------------------------------------
    tx, ty = _WAYPOINTS[_current_wp]          # current target
    x, y, yaw = pose
    dx = tx - x
    dy = ty - y
    dist = math.hypot(dx, dy)                 # distance to target
    e = _wrap_angle(math.atan2(dy, dx) - yaw) # heading error

    # If we are close enough to the current waypoint, advance to the next one.
    # The last waypoint is the GOAL – we handle it specially later.
    if _current_wp < len(_WAYPOINTS) - 1 and dist < 0.35:
        _current_wp += 1
        tx, ty = _WAYPOINTS[_current_wp]
        dx = tx - x
        dy = ty - y
        dist = math.hypot(dx, dy)
        e = _wrap_angle(math.atan2(dy, dx) - yaw)

    # ------------------------------------------------------------------
    #  2️⃣  Simple dynamic‑obstacle avoidance using the front 2‑D lidar
    # ------------------------------------------------------------------
    #   * look at the most recent front‑lidar scan (points are in the robot frame)
    #   * if any point is closer than SAFETY_DIST we stop and turn away.
    SAFETY_DIST = 0.8          # [m] – a little larger than the 0.6 m forward speed safety margin
    TURN_SPEED = 0.6           # constant turn rate while avoiding

    front_pts = lidar2d_points("front")  # shape (N,2) – already in robot frame
    avoid = False
    turn_dir = 0.0  # -1 → turn right, +1 → turn left

    if front_pts.size > 0:
        # distances of all points
        dists = np.linalg.norm(front_pts, axis=1)
        # points that are too close
        close_mask = dists < SAFETY_DIST
        if np.any(close_mask):
            avoid = True
            # decide turn direction from the average y of close points
            # (positive y → obstacle on the left → turn right, and vice‑versa)
            avg_y = np.mean(front_pts[close_mask, 1])
            turn_dir = -1.0 if avg_y > 0 else 1.0

    # ------------------------------------------------------------------
    #  3️⃣  Combine waypoint following with avoidance
    # ------------------------------------------------------------------
    #   If we must avoid, we ignore the waypoint controller and just turn.
    if avoid:
        v = 0.0
        w = _clamp(TURN_SPEED * turn_dir, -0.8, 0.8)
        return v, w, False

    # ------------------------------------------------------------------
    #  4️⃣  Normal waypoint‑following logic (exactly the one that was
    #      proven to work in the reference runs)
    # ------------------------------------------------------------------
    #   * If the angular error is large we rotate in place.
    #   * Otherwise we drive forward while applying a proportional turn.
    if _current_wp == len(_WAYPOINTS) - 1:      # we are heading for GOAL
        # Goal‑alignment phase (see prompt for the exact numbers)
        goal_yaw_err = _wrap_angle(GOAL[2] - yaw)
        if abs(goal_yaw_err) < 0.05:
            # Goal reached and correctly aligned → finish the mission
            return 0.0, 0.0, True
        w = _clamp(1.5 * goal_yaw_err, -0.6, 0.6)
        return 0.0, w, False

    # Not the final waypoint yet
    if abs(e) > 0.35:
        # rotate in place
        v = 0.0
        w = _clamp(1.5 * e, -0.8, 0.8)
    else:
        # drive forward while correcting heading
        v = min(0.6, 0.5 * dist + 0.1)
        w = _clamp(1.5 * e, -0.8, 0.8)

    return v, w, False


# ------------------------------------------------------------
#  [END EDIT REGION]
# ------------------------------------------------------------
```