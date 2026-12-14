import os, pathlib, hashlib, sys, json, math

# Purpose set by environment
PURPOSE = 'analysis and design memo'
exec(open('/work/scratch/head.py').read())

# List working directory files
work_dir = pathlib.Path('/work')
files = sorted([p.name for p in work_dir.iterdir()])
print('Working directory files:', files)

# Python version
import sys
print('Python version:', sys.version.split()[0])
# numpy version (if available)
try:
    import numpy as np
    print('NumPy version:', np.__version__)
except Exception as e:
    print('NumPy not available')

# Read base_carter_run.py
base_path = work_dir / 'base_carter_run.py'
base_text = base_path.read_text()
lines = base_text.splitlines()
line_count = len(lines)
# Count non-ASCII characters
non_ascii = sum(1 for ch in base_text if ord(ch) > 127)
# Compute sha256
sha256 = hashlib.sha256(base_text.encode('utf-8')).hexdigest()
print('base_carter_run.py line count:', line_count)
print('Non-ASCII character count:', non_ascii)
print('SHA256 prefix (12):', sha256[:12])

# Write notes.md with required sections (placeholder content for now)
notes_path = work_dir / 'scratch' / 'notes.md'
notes_content = '''
# Design Memo

## ① 입력 사실 및 계약
- `base_carter_run.py`에 정의된 `controller(t, pose, env) -> (v, w, done)` 계약.
- `env.raycast_scan()` 반환 형식: List[(bearing_rad, distance_m)]. 최대 거리 6.0m, 61 빔, 180° FOV.
- `START`와 `GOAL` 좌표 및 yaw는 `MISSION` 딕셔너리에서 제공.
- `MISSION`에 정의된 14개의 박스와 기타 고정 구조물.

## ② 성공 조건
- 최종 위치: GOAL에서 `position_tolerance_m` (0.75m) 이내.
- 최종 yaw: `yaw_tolerance_rad` (0.26rad) 이내.
- 충돌 0회.
- 시간 120s 이내.

## ③ 가정 및 가정값
- 로봇 크기: 반경 0.3m (가정, 실제 시뮬레이터와 크게 차이나지 않음).
- 제어 주기: 1/60 s.
- 명령 지연: 0 (즉시 적용).
- 센서 원점 = 로봇 중심.
- 각도 단위: 라디안, 양수는 반시계 방향.

## ④ 설계
- 목표 지향 + 장애물 회피 결합 제어.
- 목표 방향과 가장 멀리 있는 레이 거리의 방향을 가중 평균해 원하는 헤딩 결정.
- 각도 오차에 비례해 회전 속도 `w` 제어, 최대 1 rad/s.
- 전진 속도 `v`는 목표 방향과 정렬 정도에 따라 조절, 최대 1 m/s.
- 전방 15° 내 장애물 거리가 `SAFE_DIST` (0.8m) 이하이면 전진 중지하고 더 넓은 쪽으로 회전.
- 목표 도달 시 `done=True` 반환, 정지.

## ⑤ 시험 계획
- 시뮬레이터 `sim.py`에서 기본 환경(빈 레이 스캔)으로 목표 도달 테스트.
- 변형 시나리오: 센서 거리 오류, 각도 부호 반전, 응답 지연, 로봇 크기 확대 등.
- 고정 시험(suite.py) 및 무작위 시험(rand_suite.py) 구현.
- 고장 시험(edge_tests.py) 구현.

## ⑥ 진행 기록
- 셀 1: head.py 생성.
- 셀 2: 이 메모 작성.
'''
notes_path.write_text(notes_content)
print('Created notes.md')

# Summary
print('요약: 작업 디렉터리 나열, 파이썬/넘파이 버전, base 파일 통계, notes.md 작성')
