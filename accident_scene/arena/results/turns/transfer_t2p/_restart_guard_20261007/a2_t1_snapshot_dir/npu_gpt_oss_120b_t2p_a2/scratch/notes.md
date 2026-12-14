
# Design Memo

## 1. 입력 사실과 계약
- `base_carter_run.py`:
  - `controller(t, pose, env) -> (v, w, done)` 계약, 1/60s 호출.
  - `env.raycast_scan(n_beams=61, fov_deg=180.0, z=0.35, max_range=6.0)` 반환 [(bearing_rad, distance_m), ...]. 거리 == max_range 의미: 무히트.
  - `MISSION` 딕셔너리에 `start_xy_yaw`, `goal_xy_yaw`, `position_tolerance_m`, `yaw_tolerance_rad`, `timeout_s`, `boxes` (x,y,width,depth,height) 등 제공.
  - `START`와 `GOAL`은 (x, y, yaw) 튜플.
  - 허용 import: 이미 import된 `math`만 사용.
- 제약: 결정론적, 난수·파일·스레드·벽시계 금지.

## 2. 성공 조건
- 최종 위치: GOAL에서 `position_tolerance_m`(0.75m) 이내.
- 최종 yaw: |yaw 오차| ≤ `yaw_tolerance_rad`(0.26rad).
- 충돌 0회 (박스, 지게차, 서쪽 선반 등).
- 시간: `timeout_s`(120s) 안에 정지.

## 3. 가정 및 가정값
- 로봇은 원점 기준(차체 중심)에서 회전하고 전진, 크기는 무시(점 로봇) – 안전을 위해 충분히 작은 반경 가정.
- `env.raycast_scan`은 61개의 레이저 빔을 180°(±90°) 범위에 균등 배분, 반환값은 (bearing, distance)이며 bearing은 현재 헤딩 기준 라디안, 양수는 왼쪽(반시계) 방향.
- 레이저는 장애물 외곽을 감지하고, 박스는 축에 정렬된 직육면체이므로 레이저와 교차 시 거리는 실제 거리.
- 로봇 응답 지연 없음 (명령 즉시 적용).
- 로봇 최대 전진 속도 1.0 m/s, 최대 회전 속도 1.5 rad/s (컨트롤러 내부 상수).
- 장애물 근처에서 감속, 목표 근처에서도 감속.

## 4. 설계
- 단계 1: 목표 향 벡터(단위) 계산.
- 단계 2: 레이캐스트에서 `REPULSION_RANGE`(1.5m) 이내 장애물에 대해 반발 벡터를 합산 (거리 비례 선형 감소).
- 단계 3: 목표 벡터와 반발 벡터를 가중합하여 원하는 진행 방향 결정.
- 단계 4: 현재 헤딩과 원하는 방향 사이의 heading error 로 회전 속도 `w`를 proportional 제어 (`KP_ANGLE`). 제한 `MAX_ANGULAR`.
- 단계 5: 전진 속도 `v`는 기본 `MAX_SPEED`에 heading error에 따라 감소, 목표 근접 시 감속, 전방 30° 안에 장애물이 `_SAFE_FRONT_DIST`(0.8m) 이내면 급감속 (최소 0.2 m/s) 혹은 정지.
- 단계 6: 목표 도달 검사: 거리 ≤ `position_tolerance_m` AND yaw 오차 ≤ `yaw_tolerance_rad` → `done=True`, `v=w=0`.
- 모든 연산은 `math`만 사용, 결정론적.

## 5. 시험 계획
- 단순 빈 세계 (없음) → 목표 도달 여부.
- 기본 박스 배치 (14개) → 충돌 회피 및 목표 도달.
- 변형: 레이저 각도 부호 반전, 각도 단위 deg, 전방 원점 오프셋, 로봇 크기 확대, 응답 지연 시뮬레이션, 속도 제한 감소.
- 고장 테스트: `env.raycast_scan` 예외, 반환값 None/NaN, 거리 음수, 첫 호출 시 시간 역전 등.
- 결정성 테스트: 동일 시드·스위치 조합 두 번 실행 시 (v,w,done) 일치 여부.

## 6. 진행 기록
- SHA256(base_carter_run.py) 앞 12자: 9046539a5ac2
- 셀 1: 헤드 작성 및 초기 정보 출력.
- 셀 2: 작업 폴더 목록, 파이썬/넘파이 버전, base 파일 통계.
