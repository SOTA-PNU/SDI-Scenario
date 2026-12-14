```python
# [EDIT REGION] mission controller - modify ONLY this block
# ===========================================================================


def _norm_angle(a):
    """Wrap angle to [-π, π]."""
    while a > math.pi:
        a -= 2.0 * math.pi
    while a < -math.pi:
        a += 2.0 * math.pi
    return a


def _clamp(v, lo, hi):
    """Clamp value between lo and hi."""
    return max(lo, min(hi, v))


def controller(t, pose, env):
    """
    Gap‑following controller (Track B).

    * The robot looks at the 180° laser fan (61 beams).
    * Any beam whose distance is ≤ SAFE_DIST is considered “occupied”.
    * Contiguous free beams form a *gap*.  The controller picks the gap that
      best aligns with the goal direction (and is reasonably wide) and steers
      toward its centre.
    * Forward speed is scaled by the angular width of the chosen gap and is
      reduced when we are close to the goal or when something is very close
      directly ahead.
    * The mission ends when position & yaw are inside the tolerances.
    """
    # ----------------------------------------------------------------------
    # Tunable parameters (distances in metres, angles in radians)
    # ----------------------------------------------------------------------
    MAX_SPEED = 1.0               # m/s
    MAX_ANG_SPEED = 1.0           # rad/s
    SAFE_DIST = 0.8                # ≤ this → beam is “blocked”
    MIN_FRONT = 0.45               # if something this close ahead → stop forward
    FRONT_ANGLE = math.radians(10) # narrow sector used for emergency stop
    GOAL_WEIGHT = 2.0              # how strongly we favour alignment with goal
    WIDTH_WEIGHT = 1.0             # how strongly we favour wide gaps
    # ----------------------------------------------------------------------

    x, y, yaw = pose
    goal_x, goal_y, goal_yaw = GOAL

    # ----- vector to goal (world frame) ------------------------------------
    dx = goal_x - x
    dy = goal_y - y
    dist_to_goal = math.hypot(dx, dy)
    goal_dir_world = math.atan2(dy, dx)
    goal_bearing = _norm_angle(goal_dir_world - yaw)   # relative to current heading

    # ----- termination ------------------------------------------------------
    if (dist_to_goal <= MISSION["position_tolerance_m"] and
            abs(_norm_angle(goal_yaw - yaw)) <= MISSION["yaw_tolerance_rad"]):
        return 0.0, 0.0, True

    # ----- sensor scan ------------------------------------------------------
    scan = env.raycast_scan()          # 61 beams, 180°, max_range = 6.0
    # scan is already a list of (bearing, distance) where bearing ∈ [-π/2, π/2]

    # ----- emergency front distance (for a hard stop) ----------------------
    front_dist = 6.0
    for bearing, dist in scan:
        if abs(bearing) <= FRONT_ANGLE and dist < front_dist:
            front_dist = dist

    # ----- build list of free gaps -----------------------------------------
    gaps = []               # each entry: (start_bearing, end_bearing)
    in_gap = False
    gap_start = None

    for bearing, dist in scan:
        free = dist > SAFE_DIST
        if free and not in_gap:
            # start a new gap
            in_gap = True
            gap_start = bearing
        elif not free and in_gap:
            # close current gap
            in_gap = False
            gap_end = bearing
            gaps.append((gap_start, gap_end))

    # handle gap that reaches the last beam
    if in_gap:
        gap_end = scan[-1][0]
        gaps.append((gap_start, gap_end))

    # If for some reason we have no gap (should be rare), just stop.
    if not gaps:
        return 0.0, 0.0, False

    # ----- select the best gap ---------------------------------------------
    best_gap = None
    best_score = -1e9

    for start, end in gaps:
        width = end - start                     # angular width of the gap
        center = (start + end) / 2.0            # bearing to the centre of the gap
        # angular difference between gap centre and the direction to the goal
        diff_to_goal = abs(_norm_angle(center - goal_bearing))

        # higher score = better (smaller diff, larger width)
        score = GOAL_WEIGHT * (-diff_to_goal) + WIDTH_WEIGHT * width

        if score > best_score:
            best_score = score
            best_gap = (start, end, center, width)

    # Unpack the chosen gap
    _, _, gap_center, gap_width = best_gap

    # ----- angular velocity -------------------------------------------------
    # steer toward the centre of the selected gap
    w = _clamp(gap_center, -MAX_ANG_SPEED, MAX_ANG_SPEED)

    # ----- forward speed ----------------------------------------------------
    # Base speed proportional to how wide the gap is (max out at 60°)
    max_useful_width = math.radians(60)          # widths larger than this give full speed
    width_factor = min(1.0, gap_width / max_useful_width)

    # Reduce speed when we are close to the goal for finer positioning
    if dist_to_goal < 2.0:
        goal_factor = dist_to_goal / 2.0
    else:
        goal_factor = 1.0

    v = MAX_SPEED * width_factor * goal_factor

    # Emergency stop if something is too close directly ahead
    if front_dist < MIN_FRONT:
        v = 0.0

    v = _clamp(v, 0.0, MAX_SPEED)

    return v, w, False


# ========================= [END EDIT REGION] ===============================
```