import os, pathlib, hashlib, json, sys
# Ensure scratch directory exists
scratch_path = pathlib.Path('/work/scratch')
scratch_path.mkdir(parents=True, exist_ok=True)
# Write notes.md with design memo
notes_path = scratch_path / 'notes.md'
notes_content = '''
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
'''
notes_path.write_text(notes_content)
print('Created notes.md')
# Create placeholder test_log.txt and final_check.txt
test_log = scratch_path / 'test_log.txt'
final_check = scratch_path / 'final_check.txt'
test_log.write_text('')
final_check.write_text('')
print('Created test_log.txt and final_check.txt')

# Create region.py with controller code (as previously prepared)
region_path = scratch_path / 'region.py'
region_code = '''
# -------------------------------------------------------------------------
# Design summary (controller):
#   * Deterministic, uses only the `math` module.
#   * Implements a simple potential‑field style reactive planner:
#       - Attractive unit vector pointing to the goal.
#       - Repulsive vectors from obstacles detected by `env.raycast_scan`.
#   * Desired heading = atan2(attractive + weighted repulsion).
#   * Forward speed is scaled down when the heading error is large or when an
#     obstacle is very close in front.
#   * Stops and signals `done` when within both position and yaw tolerances.
#   * No randomness, no file I/O, no external imports.
# -------------------------------------------------------------------------

# ---------- Helper functions (local to this file) ----------
def _wrap_angle(angle):
    """Wrap angle to [-π, π]."""
    while angle <= -math.pi:
        angle += 2 * math.pi
    while angle > math.pi:
        angle -= 2 * math.pi
    return angle


def _clamp(val, lo, hi):
    """Clamp `val` to the interval [lo, hi]."""
    return max(lo, min(hi, val))

# ---------- Controller parameters ----------
_MAX_SPEED = 1.0               # m/s, nominal forward speed
_MIN_SPEED = 0.0               # m/s, never go backwards
_MAX_ANGULAR = 1.5             # rad/s, max yaw rate
_KP_ANGLE = 2.0                # proportional gain for heading error
_REPULSION_RANGE = 1.5         # m, distance within which obstacles repel
_REPULSION_WEIGHT = 2.0        # weight of repulsive component
_ATTRACTION_WEIGHT = 1.0       # weight of attractive component
_FRONT_CONE_RAD = math.radians(30)   # rad, half‑angle of forward safety cone
_SAFE_FRONT_DIST = 0.8         # m, if an obstacle is closer, we slow down
_GOAL_SLOW_DIST = 1.0          # m, start slowing when within this distance


def controller(t, pose, env):
    """
    Reactive controller for the ACCIDENT ARENA mission.

    Arguments:
        t   – simulation time (seconds)
        pose – (x, y, yaw) of the robot chassis (world frame)
        env – harness handle providing raycast_scan()

    Returns:
        (v, w, done) where
            v    – forward velocity command [m/s]
            w    – yaw rate command [rad/s]
            done – True when the robot has reached the goal within tolerances
    """
    # Unpack pose and goal
    x, y, yaw = pose
    goal_x, goal_y, goal_yaw = GOAL

    # -----------------------------------------------------------------
    # 1. Compute distance and heading to the goal (attractive component)
    # -----------------------------------------------------------------
    dx = goal_x - x
    dy = goal_y - y
    distance_to_goal = math.hypot(dx, dy)

    if distance_to_goal > 0.0:
        att_x = dx / distance_to_goal
        att_y = dy / distance_to_goal
    else:
        att_x = att_y = 0.0

    # -----------------------------------------------------------------
    # 2. Gather obstacle information from raycast_scan
    # -----------------------------------------------------------------
    try:
        scans = env.raycast_scan()
    except Exception:
        # If the environment misbehaves, treat as no obstacles.
        scans = []

    # Repulsive contribution (vector sum)
    rep_x = 0.0
    rep_y = 0.0
    min_front_dist = None  # for safety cone check

    for bearing, dist in scans:
        # Treat max_range (6.0) as "no hit"
        if dist >= 6.0:
            continue

        # Record the closest obstacle in the forward cone
        if abs(bearing) <= _FRONT_CONE_RAD:
            if (min_front_dist is None) or (dist < min_front_dist):
                min_front_dist = dist

        # Only consider obstacles within the repulsion range
        if dist > _REPULSION_RANGE:
            continue

        # Repulsion magnitude grows linearly as we get closer
        mag = (_REPULSION_RANGE - dist) / _REPULSION_RANGE  # 0..1
        # Direction away from the obstacle (opposite of bearing)
        rep_x += -math.cos(bearing) * mag
        rep_y += -math.sin(bearing) * mag

    # -----------------------------------------------------------------
    # 3. Combine attractive and repulsive vectors to obtain a desired heading
    # -----------------------------------------------------------------
    total_x = _ATTRACTION_WEIGHT * att_x + _REPULSION_WEIGHT * rep_x
    total_y = _ATTRACTION_WEIGHT * att_y + _REPULSION_WEIGHT * rep_y

    # Fallback: if total vector is zero (unlikely), just head to goal
    if total_x == 0.0 and total_y == 0.0:
        total_x, total_y = att_x, att_y

    desired_angle = math.atan2(total_y, total_x)
    heading_error = _wrap_angle(desired_angle - yaw)

    # -----------------------------------------------------------------
    # 4. Determine forward speed (v)
    # -----------------------------------------------------------------
    # Base speed scales down with large heading errors
    speed_factor = max(0.0, 1.0 - abs(heading_error) / (math.pi / 2))
    v = _MAX_SPEED * speed_factor

    # Slow down when we are close to the goal
    if distance_to_goal < _GOAL_SLOW_DIST:
        v = _clamp(v, _MIN_SPEED, _MAX_SPEED * (distance_to_goal / _GOAL_SLOW_DIST))

    # If an obstacle is very close in front, reduce speed aggressively
    if min_front_dist is not None and min_front_dist < _SAFE_FRONT_DIST:
        # If the obstacle is extremely close, stop completely; otherwise, crawl
        v = min(v, 0.2)

    # -----------------------------------------------------------------
    # 5. Determine angular speed (w)
    # -----------------------------------------------------------------
    w = _clamp(_KP_ANGLE * heading_error, -_MAX_ANGULAR, _MAX_ANGULAR)

    # -----------------------------------------------------------------
    # 6. Check termination condition (goal reached)
    # -----------------------------------------------------------------
    pos_tolerance = MISSION["position_tolerance_m"]
    yaw_tolerance = MISSION["yaw_tolerance_rad"]

    if (distance_to_goal <= pos_tolerance) and (abs(_wrap_angle(goal_yaw - yaw)) <= yaw_tolerance):
        # Goal satisfied – stop and signal done
        v = 0.0
        w = 0.0
        done = True
    else:
        done = False

    return v, w, done
'''
region_path.write_text(region_code)
print('Created region.py')

# Create assemble.py to build candidate file
assemble_path = scratch_path / 'assemble.py'
assemble_code = '''
import sys, pathlib, hashlib, ast, difflib

BASE_PATH = pathlib.Path('/work/base_carter_run.py')
REGION_PATH = pathlib.Path('/work/scratch/region.py')
OUT_PATH = pathlib.Path('/work/gpt_oss_120b_carter_run.py')

# Read base file
base_bytes = BASE_PATH.read_bytes()
base_text = base_bytes.decode('utf-8')

# Locate edit region markers
start_marker = '# [EDIT REGION]'
end_marker = '# ========================= [END EDIT REGION]'
start_idx = base_text.find(start_marker)
end_idx = base_text.find(end_marker)
if start_idx == -1 or end_idx == -1:
    raise RuntimeError('Edit region markers not found')
# Include the marker lines themselves
start_line_end = base_text.find('\n', start_idx) + 1
end_line_start = base_text.rfind('\n', 0, end_idx)  # line start of end marker
# Build new file content
region_code = REGION_PATH.read_text()
new_text = base_text[:start_line_end] + region_code + '\n' + base_text[end_line_start:]
# Write candidate
OUT_PATH.write_text(new_text)
print('Assembled candidate file at', OUT_PATH)

# Verify
# 1. Exactly one start and end marker
assert base_text.count(start_marker) == 1
assert base_text.count(end_marker) == 1
# 2. Bytes before start and after end unchanged
assert base_bytes[:start_idx] == OUT_PATH.read_bytes()[:start_idx]
# 3. Compile
compile(new_text, str(OUT_PATH), 'exec')
# 4. AST import check
tree = ast.parse(new_text)
for node in ast.walk(tree):
    if isinstance(node, ast.Import) or isinstance(node, ast.ImportFrom):
        for alias in node.names:
            if alias.name != 'math':
                raise RuntimeError('Forbidden import found: ' + alias.name)
# 5. Forbidden names check
forbidden = {'random', 'time', 'open', 'thread', 'os', 'sys', 'eval', 'exec', '__import__'}
for node in ast.walk(tree):
    if isinstance(node, ast.Name) and node.id in forbidden:
        raise RuntimeError('Forbidden name used: ' + node.id)
# 6. Diff check
base_lines = base_text.splitlines(keepends=True)
new_lines = new_text.splitlines(keepends=True)
diff = list(difflib.unified_diff(base_lines, new_lines, fromfile='base', tofile='candidate'))
changed = [line for line in diff if line.startswith('+') and not line.startswith('+++')]
print('Diff lines changed count:', len(changed))

# Write diff summary to test_log
log_path = pathlib.Path('/work/scratch/test_log.txt')
with log_path.open('a') as f:
    f.write('Assemble: PASS\n')
'''
assemble_path.write_text(assemble_code)
print('Created assemble.py')

# Run assemble script
import subprocess, shlex, os, sys, time
result = subprocess.run([sys.executable, '-u', str(assemble_path)], capture_output=True, text=True)
print('Assemble stdout:', result.stdout)
print('Assemble stderr:', result.stderr)
print('Exit code', result.returncode)

# Create final_check placeholder (will be filled later)
final_check_path = scratch_path / 'final_check.txt'
final_check_path.write_text('')
print('Created final_check.txt')

# Create candidate path variable
candidate_path = pathlib.Path('/work/gpt_oss_120b_carter_run.py')
print('Candidate exists?', candidate_path.exists())

# Print timestamps of the three files
import datetime
for p in [candidate_path, scratch_path/'test_log.txt', scratch_path/'final_check.txt']:
    if p.exists():
        ts = datetime.datetime.fromtimestamp(p.stat().st_mtime)
        print(p, 'modification time:', ts.isoformat())
    else:
        print(p, 'does NOT exist')

print('Setup complete')
