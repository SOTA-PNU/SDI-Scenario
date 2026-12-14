# A-4 와 B-5-11 비교 (프롬프트, base)

사용자 요청(2026-10-29): "프롬프트 변화를 그냥 A-4 와 B-5-11로만", "베이스 코드 차이도 A-4랑 B-5-11일 때만".
판별 변화는 `prompt_base_history_A4_to_B5_12.md` 에 있다.

## 프롬프트 (PROMPT_A4.md 12,265자, PROMPT_B5_11.md 31,617자)

| 항목 | A-4 | B-5-11 |
|---|---|---|
| 과제와 판정 | START → GOAL, 위치 0.75 m, yaw 0.26 rad, 충돌 0, 600 s | 같음 |
| 장면 | 상자와 고정 구조물만, 시험과 채점이 같은 장면 | 같은 장면에 움직이는 물체가 있음(위치와 움직임은 알리지 않음), 비켜 주지 않고 멈춰 있어도 닿으면 충돌 |
| 경로 | 경유점 직접 설계(숫자로 적어도 됨), 고정 구조물 좌표 표 | 손으로 고른 좌표 금지, 지도로 경로 계산(지도와 함수는 base) |
| 추종 방법 | v ≤ 0.6, w ≤ 0.8 (검증된 식) | 같음 |
| 센서 | `env.raycast_scan()` 있으나 쓰지 않아도 됨 | 탑재 센서(ROS 2) 사용과 장애물을 만나면 우회를 요구, 네 센서 기본 코드(base), 보는 범위 표, 라이다 점의 시점, 지도에 없는 점에만 반응 |
| import | `math` 만 | numpy, rclpy, ROS 메시지, heapq, collections(base) |
| 답 형식 | 파일 전문 출력 | `[EDIT REGION]` 블록만, python 코드 블록 하나 |
| 시험 | 회차당 10번 | 한도 없음, 첫 응답은 시험, pass 전 제출 금지 |
| 시험 뒤 작업 | 없음 | 세 단계(추리기, 원인, 기록 주석), DBG 찍는 법, 움직이는 물체와 부딪혔을 때 |
| 교훈 | 곧장 가면 상자 00–02 충돌, 고정 구조물 좌표, 손 경유점 실패 | 실험별 교훈 여러 개, 지도 오차 0.21 m |
| 그 밖 | — | 벽시계 1,700 s 제한, 같은 코드도 결과가 다를 수 있음, '지금 할 일' 절 |

## base (base_carter_run_a2.py 103줄, base_carter_run_ros_map_dbg_heapq_lidartime.py 392줄)

| 항목 | A-4 base | B-5-11 base |
|---|---|---|
| 미션 정의 | MISSION, START, GOAL | 같음(글자까지) |
| controller 계약 | controller(t, pose, env), 1/60 s | 같음 |
| env | 하네스 핸들 `env.raycast_scan()`(61빔, 전방 180°, 6 m) | None, 로봇 센서만 |
| 센서 코드 | 없음 | ROS 2 구독: lidar2d_points(앞, 뒤), lidar3d_points, camera_image, camera_project, camera_ray, to_world |
| 지도 | 없음 | WALLS, 고정물 43개, map_rects, map_clearance, segment_clearance, unmapped_points |
| import | math | numpy, heapq, collections, deque 추가 |
| DBG | 없음 | DBG 줄을 0.5 s 에 한 줄로 줄이는 print |
| 설명문 | — | lidar2d_points, to_world 에 스캔 시점 정정 |
| 실행부 | run_mission(controller) | _robot_only 로 env=None, DBG 시각 기록 |
| [EDIT REGION] | 78행 | 359행 |
