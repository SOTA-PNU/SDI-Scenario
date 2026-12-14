import os, sys, pathlib, hashlib, json, textwrap, datetime, platform

# Create scratch directory
scratch_path = pathlib.Path('/work/scratch')
scratch_path.mkdir(parents=True, exist_ok=True)

# Write head.py
head_content = '''import sys, json, time, pathlib
sys.stdout.reconfigure(line_buffering=True)
if '/work/scratch' not in sys.path:
    sys.path.insert(0, '/work/scratch')
_p = pathlib.Path('/work/scratch/budget.json')
_b = json.loads(_p.read_text()) if _p.exists() else {'answer': 0}
if globals().get('NEW_ANSWER') or _b['answer'] == 0:
    _b = {'answer': _b['answer'] + 1, 'cell': 0, 't0': time.time()}
_b['cell'] += 1
_p.write_text(json.dumps(_b))
print(f"[답 {_b['answer']} · 셀 {_b['cell']}/28 · 첫 셀부터 {(time.time() - _b['t0']) / 60:.0f}분] 목적: {globals().get('PURPOSE', '?')}")
'''  # triple quotes for string
(head_path := scratch_path / 'head.py').write_text(head_content)

# Compute base_carter_run.py info
base_path = pathlib.Path('/work/base_carter_run.py')
if not base_path.is_file():
    print('base_carter_run.py not found')
    raise SystemExit(1)
base_text = base_path.read_text(encoding='utf-8')
lines = base_text.splitlines()
line_count = len(lines)
non_ascii = sum(1 for c in base_text if ord(c) > 127)
sha256 = hashlib.sha256(base_text.encode('utf-8')).hexdigest()[:12]

# List files in work directory
work_files = sorted(os.listdir('/work'))

# Python and numpy versions
python_version = sys.version.split('\n')[0]
try:
    import numpy as np
    numpy_version = np.__version__
except Exception:
    numpy_version = 'not installed'

# Write notes.md with required sections
notes_path = scratch_path / 'notes.md'
notes_content = f"""# Design memo and progress log

## 1. 입력 사실 및 계약
- `base_carter_run.py` 파일에 정의된 `MISSION` 딕셔너리 (라인 {lines.index('MISSION = dict(start_xy_yaw=(-9.0, -10.8, 1.0138),')+1}~) 에 시작·목표 위치·yaw·장애물 정보가 제공됨.
- `START = MISSION[\"start_xy_yaw\"]` 와 `GOAL = MISSION[\"goal_xy_yaw\"]` 로 로봇 초기·목표 pose 제공.
- `env.raycast_scan(n_beams=61, fov_deg=180.0, z=0.35, max_range=6.0)` 은 현재 헤딩 기준 180° 범위 61 빔 레이캐스트 반환, 거리 `max_range` 은 무히트.
- 컨트롤러 시그니처: `controller(t, pose, env) -> (v, w, done)` 매 1/60 s 호출.

## 2. 성공 조건
- 최종 위치: 목표 위치에서 `position_tolerance_m = {base_text.split('position_tolerance_m=')[1].split(',')[0].strip()}` m 이내.
- 최종 yaw: `|yaw_error| ≤ {base_text.split('yaw_tolerance_rad=')[1].split(',')[0].strip()}` rad.
- 충돌 0회 (박스·기둥·선반 모두).
- 시간: `timeout_s = {base_text.split('timeout_s=')[1].split(',')[0].strip()}` s 내 정지.

## 3. 가정 및 가정값
- 로봇 차체는 반경 약 0.4 m 원형으로 가정 (충돌 판정에 충분히 보수적).
- 센서 빔 방위각은 **CCW 양수**이며 `0`은 현재 헤딩 방향.
- `env.raycast_scan` 호출이 항상 리스트 반환, 비정상 값은 무시한다.
- 명령 응답 지연은 무시 (즉시 적용) – 시뮬레이터에서 지연이 있더라도 안전 마진을 둔다.

## 4. 설계
- **잠재장(포텐셜 필드)** 기반: 목표 방향에 끌리는 attractive 벡터와 근접 장애물에 반발하는 repulsive 벡터를 합산.
- 원하는 헤딩을 계산하고 **비례 각속도** (`w = Kp * angle_error`) 로 회전, 최대 `W_MAX` 제한.
- 전진 속도 `v` 는 목표 방향 정렬 정도와 앞쪽 장애물 거리(`SAFE_DIST`)에 비례, 최대 `V_MAX` 제한.
- 목표 도달 시 `done=True` 반환 후 정지.
- 안전 거리 `SAFE_DIST = 0.8 m` 이하 장애물에 대해 속도 감소, `MIN_FRONT_DIST = 0.2 m` 이하에서는 정지.

## 5. 시험 계획
- **단순 시나리오**: 빈 공간에서 목표까지 이동, 충돌 없음.
- **장애물 시나리오**: 제공된 14개 박스를 그대로 배치, 경로 탐색 검증.
- **엣지 테스트**: 센서 반환값이 `None`, 비정상 거리, 빈 리스트 등.
- **파라미터 변형**: 로봇 반경 확대, 응답 지연 인위적 증가, 센서 방위각 부호 반전 등.

## 6. Base SHA‑256 (앞 12자리)
- `{sha256}`

## 7. 진행 기록
- 셀 1: 작업 디렉터리 초기화, head.py 작성, 파일·버전 정보 기록, notes.md 초기화.
"""
notes_path.write_text(notes_content, encoding='utf-8')

# Output summary
print('Workspace initialized.')
print('Base file lines:', line_count)
print('Non‑ASCII chars:', non_ascii)
print('SHA‑256 (12):', sha256)
print('Work directory contents:', work_files)
print('Python version:', python_version)
print('NumPy version:', numpy_version)
