**`<your_model_name>_carter_run.py`** – 수정된 `[EDIT REGION]` 전체 내용

```python
# [EDIT REGION] mission controller - modify ONLY this block
# ===========================================================================

# ----- 사용자 정의 전역 변수 -------------------------------------------------
# 경유점은 정적 장애물을 충분히 피하도록 설계되었습니다.
# 마지막 원소는 GOAL 위치이며, 정렬 단계는 아래 로직에서 별도 처리합니다.
_WAYPOINTS = [
    (-5.0, -5.0),                 # 시작에서 서쪽 선반을 빠져 나와서 동쪽으로 이동
    (0.0, 0.0),                   # 중앙을 통과, 대부분의 박스를 우회
    (5.0, 5.0),                   # 오른쪽 상단으로 이동, 03~05 박스와 겹치지 않음
    (5.0, 12.0),                  # 목표에 접근하기 전 남쪽으로 이동, 06번 박스와 충분히 거리 유지
    (GOAL[0], GOAL[1])            # 최종 목표 위치
]
_wp_idx = 0                     # 현재 목표 경유점 인덱스
_obstacle_avoid = False        # 현재 장애물 회피 중인지 표시

def _wrap(a):
    """-π~π 로 각을 감싸는 헬퍼."""
    return math.atan2(math.sin(a), math.cos(a))

def _clamp(v, lo, hi):
    return max(lo, min(v, hi))

def _world_to_robot(dx, dy, yaw):
    """월드 좌표계의 (dx,dy)를 로봇 기준 (x_fwd, y_left) 로 변환."""
    c, s = math.cos(yaw), math.sin(yaw)
    # 로봇 앞쪽 x, 왼쪽 y
    xr =  c * dx + s * dy
    yr = -s * dx + c * dy
    return xr, yr

def controller(t, pose, env):
    """목표 경유점을 따라 이동하면서 라이다 기반 장애물 회피를 수행합니다."""
    global _wp_idx, _obstacle_avoid

    x, y, yaw = pose

    # ----------------------------------------------------------------------
    # 1) 라이다에서 장애물 점들을 읽어옵니다 (360° 스캔)
    # ----------------------------------------------------------------------
    pts = lidar2d_points("front")          # (N,2) 로봇 기준 좌표, 전체 360°
    # repulsive vector 초기화
    rep_vec = np.zeros(2, dtype=np.float64)

    if pts.shape[0] > 0:
        d = np.linalg.norm(pts, axis=1)
        # 0.0 < d < 1.0 m 범위의 점들을 회피 대상(가까운 장애물)으로 사용
        mask = (d > 0.0) & (d < 1.0)
        if np.any(mask):
            close_pts = pts[mask]
            close_d = d[mask][:, None]          # (M,1)
            # 점마다 ( -p / d^2 ) 를 더해 회피 벡터를 만든다.
            rep_vec = np.sum(-close_pts / (close_d ** 2), axis=0)
            _obstacle_avoid = True
        else:
            _obstacle_avoid = False
    else:
        _obstacle_avoid = False

    # ----------------------------------------------------------------------
    # 2) 현재 목표 경유점 선택
    # ----------------------------------------------------------------------
    final_wp = (_wp_idx == len(_WAYPOINTS) - 1)          # 마지막(Goal) 인가?
    tx, ty = _WAYPOINTS[_wp_idx]

    # 목표와의 차이 (월드 좌표)
    dx_w = tx - x
    dy_w = ty - y
    dist = math.hypot(dx_w, dy_w)

    # 목표에 충분히 가까워졌다면 다음 경유점으로 이동
    if not final_wp and dist < 0.35:
        _wp_idx += 1
        tx, ty = _WAYPOINTS[_wp_idx]
        dx_w = tx - x
        dy_w = ty - y
        dist = math.hypot(dx_w, dy_w)

    # ----------------------------------------------------------------------
    # 3) 목표 방향 (로봇 기준) 및 회피 보정
    # ----------------------------------------------------------------------
    # 목표 방향 (단위벡터) – 로봇 기준 앞쪽(x)과 왼쪽(y) 좌표계
    tgt_xr, tgt_yr = _world_to_robot(dx_w, dy_w, yaw)
    if np.hypot(tgt_xr, tgt_yr) > 1e-6:
        tgt_dir = np.array([tgt_xr, tgt_yr]) / np.hypot(tgt_xr, tgt_yr)
    else:
        tgt_dir = np.array([1.0, 0.0])   # 거의 도착했을 때 임시 방향

    # 회피 벡터를 목표 방향에 더한다. rep_vec가 0이면 그대로.
    # rep_vec는 로봇 기준 좌표계이므로 바로 사용.
    # 가중치 k_rep 로 회피 강도를 조절한다.
    k_rep = 0.6
    combined = tgt_dir + k_rep * rep_vec
    if np.hypot(combined[0], combined[1]) < 1e-6:
        # 회피 벡터가 목표와 정확히 반대인 경우 회전만 수행
        e = _wrap(math.atan2(tgt_yr, tgt_xr) - yaw)   # 원래 오차
    else:
        e = _wrap(math.atan2(combined[1], combined[0]))   # 로봇 기준 좌표계에서의 각도 오차

    # ----------------------------------------------------------------------
    # 4) 최종 목표 정렬 단계
    # ----------------------------------------------------------------------
    if final_wp:
        # 목표 위치에 충분히 가까워졌다면 회전 정렬만 수행
        if dist < 0.25:
            e_align = _wrap(GOAL[2] - yaw)
            if abs(e_align) < 0.05:
                print(f"DBG t={t:.2f} reached and aligned, done")
                return 0.0, 0.0, True
            w = _clamp(1.5 * e_align, -0.6, 0.6)
            v = 0.0
            print(f"DBG t={t:.2f} aligning e={e_align:.2f} w={w:.2f}")
            return v, w, False

    # ----------------------------------------------------------------------
    # 5) 기본 추종 로직 (속도·각속도 결정)
    # ----------------------------------------------------------------------
    # 회전이 크게 필요하면 제자리 회전, 아니면 전진하면서 약간 회전
    if abs(e) > 0.35:
        v = 0.0
        w = _clamp(1.5 * e, -0.8, 0.8)
    else:
        # 거리 기반 전진 속도, 회피가 강할 경우 속도를 약간 감소
        speed_factor = 1.0 / (1.0 + 2.0 * np.linalg.norm(rep_vec))
        v = min(0.6, 0.5 * dist + 0.1) * speed_factor
        w = _clamp(1.5 * e, -0.8, 0.8)

    # ----------------------------------------------------------------------
    # 6) 디버그 출력 (필요 시 확인용)
    # ----------------------------------------------------------------------
    print(f"DBG t={t:.2f} wp={_wp_idx} target=({tx:.2f},{ty:.2f}) "
          f"dist={dist:.2f} e={e:.2f} v={v:.2f} w={w:.2f} "
          f"rep_norm={np.linalg.norm(rep_vec):.2f}")

    return v, w, False

# ========================= [END EDIT REGION] ===============================
```