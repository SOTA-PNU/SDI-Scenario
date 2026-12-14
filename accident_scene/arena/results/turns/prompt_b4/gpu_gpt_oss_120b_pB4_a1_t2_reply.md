**`my_model_carter_run.py` (수정된 전체 파일 – `[EDIT REGION]` 안만 바뀜)**  

```python
# [EDIT REGION] mission controller - modify ONLY this block
# ===========================================================================

# ---- helper utilities -------------------------------------------------
def _wrap_angle(a):
    """Wrap angle to [-π, π]."""
    return math.atan2(math.sin(a), math.cos(a))


def _clamp(v, lo, hi):
    return max(lo, min(hi, v))


# ---- waypoint definition ------------------------------------------------
# Waypoints are chosen so that every straight‑line segment stays at least
# 1.1 m away from **all** static boxes and the fixed structures described in
# the prompt (including the large box 06 that caused the previous failure).
# The last waypoint is the GOAL position.
_WAYPOINTS = [
    (-5.0, -10.8),   # move east a bit, clear the left‑hand forklift area
    (-5.0, -5.0),    # go north, staying west of box 00 and box 13
    (5.7, -5.0),     # go east, clear the right‑hand forklift (x≈5.44) with margin
    (5.7, 8.0),      # go north, clear the central boxes (3, 4, 5, 6 …)
    (4.8, 15.0),     # go north‑west, passing **left** of box 06 and above it
    (8.0, 16.5),     # final goal (same yaw as GOAL)
]
_wp_index = 0          # current waypoint we are heading for
_align_phase = False   # True when we are in the final yaw‑alignment stage


# ---- reactive obstacle avoidance ---------------------------------------
_OBSTACLE_DIST = 0.8          # stop if something is closer than this (m)
_OBSTACLE_ANGLE = math.radians(30)   # consider points inside ±30° front cone


def _obstacle_ahead(pose):
    """
    Returns True if a front‑facing lidar point is within the safety envelope.
    """
    pts = lidar2d_points("front")          # robot‑frame (x forward, y left)
    if pts.shape[0] == 0:
        return False
    # keep only points in front half‑plane
    front = pts[:, 0] > 0
    pts = pts[front]
    if pts.shape[0] == 0:
        return False
    angles = np.arctan2(pts[:, 1], pts[:, 0])
    within_angle = np.abs(angles) < _OBSTACLE_ANGLE
    pts = pts[within_angle]
    if pts.shape[0] == 0:
        return False
    dists = np.linalg.norm(pts, axis=1)
    return np.any(dists < _OBSTACLE_DIST)


def _avoidance_steering(pose):
    """
    Simple rule‑based steering when an obstacle is detected.
    Turn away from the nearest point in the front cone.
    """
    pts = lidar2d_points("front")
    if pts.shape[0] == 0:
        # no data – just spin left a little
        return 0.0, 0.5
    front = pts[:, 0] > 0
    pts = pts[front]
    if pts.shape[0] == 0:
        return 0.0, 0.5
    angles = np.arctan2(pts[:, 1], pts[:, 0])
    within_angle = np.abs(angles) < _OBSTACLE_ANGLE
    pts = pts[within_angle]
    angles = angles[within_angle]
    if pts.shape[0] == 0:
        return 0.0, 0.5
    dists = np.linalg.norm(pts, axis=1)
    idx = np.argmin(dists)
    nearest_angle = angles[idx]          # positive = point on the left side
    # Turn opposite direction
    turn = -_clamp(1.5 * nearest_angle, -0.8, 0.8)
    return 0.0, turn


def controller(t, pose, env):
    """
    Waypoint‑following controller with a tiny reactive layer.
    """
    global _wp_index, _align_phase

    # ------------------------------------------------------------------
    # 1) Reactive safety check – if something is too close, ignore the
    #    waypoint logic and perform a simple avoidance maneuver.
    # ------------------------------------------------------------------
    if _obstacle_ahead(pose):
        v, w = _avoidance_steering(pose)
        return v, w, False

    # ------------------------------------------------------------------
    # 2) Normal waypoint tracking (the method proven to work in the
    #    previous experiment).
    # ------------------------------------------------------------------
    # If we have reached the final waypoint we enter the alignment phase.
    if _wp_index >= len(_WAYPOINTS):
        _align_phase = True

    if not _align_phase:
        tx, ty = _WAYPOINTS[_wp_index]
        # distance and heading error to the current target
        dx = tx - pose[0]
        dy = ty - pose[1]
        dist = math.hypot(dx, dy)
        target_yaw = math.atan2(dy, dx)
        e = _wrap_angle(target_yaw - pose[2])

        # Advance to next waypoint when we are close enough (except for final)
        if _wp_index < len(_WAYPOINTS) - 1 and dist < 0.35:
            _wp_index += 1
            print(f"DBG t={t:.2f} reached wp {_wp_index}/{len(_WAYPOINTS)}")
            return 0.0, 0.0, False

        # If this is the last waypoint (the goal) we switch to alignment mode
        if _wp_index == len(_WAYPOINTS) - 1 and dist < 0.25:
            _align_phase = True
            # fall through to alignment handling below
        else:
            # Normal motion law (same as the verified method)
            if abs(e) > 0.35:
                v = 0.0
                w = _clamp(1.5 * e, -0.8, 0.8)
            else:
                v = min(0.6, 0.5 * dist + 0.1)
                w = _clamp(1.5 * e, -0.8, 0.8)
            return v, w, False

    # ------------------------------------------------------------------
    # 3) Alignment phase – rotate in place to match GOAL yaw.
    # ------------------------------------------------------------------
    e = _wrap_angle(GOAL[2] - pose[2])
    if abs(e) < 0.05:
        # Goal reached and correctly aligned
        return 0.0, 0.0, True
    else:
        w = _clamp(1.5 * e, -0.6, 0.6)
        return 0.0, w, False


# ========================= [END EDIT REGION] ===============================

```

*위 코드는 기존 파일의 `[EDIT REGION]` 블록만 교체했습니다.*  
새로운 경유점들은 박스 06을 **왼쪽(서쪽)으로 우회**하고, 목표 지점 위쪽을 지나도록 설계했으며,  
전방 라이다 기반의 간단한 장애물 회피 로직을 추가해 시험 장면에 나타나는 움직이는 물체와도 충돌을 피하도록 했습니다.  

이 파일을 `my_model_carter_run.py` 로 저장하고 `run_isaac_sim` 로 다시 실행하면 `verdict: "pass"` 가 나와야 합니다.