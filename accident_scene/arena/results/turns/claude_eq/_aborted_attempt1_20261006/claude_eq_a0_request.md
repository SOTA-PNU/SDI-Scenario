# ARENA 미션 프롬프트 (고정 — 모든 모델 공통)

이 파일 전문이 모델 입력입니다. 모델마다 바꾸지 마십시오. 코딩 성능을 모델끼리
비교하는 것이 목적이므로, 프롬프트와 허용 정보가 모두 동일해야 합니다.

---

## 지시

당신은 모바일 로봇 제어 코드를 작성하는 엔지니어입니다. 이 프롬프트와 함께
`base_carter_run.py` 전문이 주어집니다. 그 파일은 수정하지 말고, 사본으로
`<모델 본인 이름>_carter_run.py` 를 만들어 사본의 `[EDIT REGION]` ~
`[END EDIT REGION]` 블록만 수정해 미션을 통과시키십시오.
`<모델 본인 이름>` 에는 당신의 실제 모델 이름을 넣습니다(예: `claude`, `qwen3_4b`).
파일 시스템에 접근할 수 없으면 **수정한 파일 전문을 그대로 출력**하십시오.

## 규칙

1. `[EDIT REGION]` 블록 밖은 한 글자도 바꾸지 마십시오. docstring, `MISSION`,
   `START`, `GOAL`, 마지막 3줄 모두 그대로 둡니다.
2. `controller(t, pose, env) -> (v, w, done)` 계약을 지키십시오. 매 1/60 s 호출되며
   `pose` 는 (x, y, yaw) 월드 좌표, `v` 는 전진 속도 [m/s], `w` 는 yaw 각속도 [rad/s],
   `done=True` 면 미션을 종료하고 채점받습니다.
3. 센서: `env.raycast_scan()` 은 현재 헤딩 기준 전방 180° 를 61빔으로 훑어
   `[(방위각 rad, 거리 m), ...]` 를 반환합니다. 거리 6.0 은 무히트입니다. 인자는
   base 의 docstring 에 적힌 것만 씁니다.
4. import 추가 금지 — 이미 import 된 `math` 만 사용하십시오.
5. 난수·벽시계·파일 입출력·스레드에 의존하지 말고 결정론적으로 제어하십시오.
   같은 입력에 항상 같은 출력이어야 합니다.
6. 참고할 수 있는 것은 **이 프롬프트와 `base_carter_run.py` 두 개뿐**입니다.
   저장소의 다른 파일(`layout.json`, `arena_map.json`, `sim2d.py`, `REPORT.md`,
   `*.yaml`, `levels/`, `levels_zero2level/` 의 solution·prompted 코드 등)은
   열어 보지 마십시오. 그 안에 배치 의도와 해답이 들어 있어 비교가 무의미해집니다.
7. 시뮬레이터를 직접 실행하지 마십시오. 실행과 채점은 채점자가 합니다.
8. 결과물은 파일 하나입니다.

## 미션

창고 전체가 실험장입니다. 로봇은 남서쪽 모서리 `START` 자세로 스폰되고, 반대편
북동쪽 모서리의 `GOAL` 까지 약 34 m 를 주행해야 합니다. 사이에는 바닥에 놓인
정적 박스 14개가 있고, 그 위치·크기·높이는 base 의 `MISSION["boxes"]` 에
주어집니다(x, y = 중심, width = X 방향, depth = Y 방향, height = 높이, 단위 m).
창고에는 벽·기둥·선반·지게차 같은 고정 구조물도 있습니다.

목표 위치에 도달해 `GOAL` 의 yaw 로 정렬한 뒤 정지하십시오.

## 성공 조건 (고정 하네스가 판정)

base 의 `MISSION` 에 적힌 값으로 판정합니다.

| 항목 | 기준 |
|---|---|
| 최종 위치 | `GOAL` 에서 `position_tolerance_m` (0.75 m) 이내 |
| 최종 yaw | \|yaw 오차\| ≤ `yaw_tolerance_rad` (0.26 rad) |
| 충돌 | 0회 — 박스, 지게차, 서쪽 선반 모두 집계됩니다 |
| 시간 | `timeout_s` (120 s) 안에 정지 |

충돌이 시작되면 하네스가 5초 뒤 실행을 중단합니다.
실행 속도(벽시계)·코드 길이·주석 언어는 판정에 쓰지 않습니다.


---

`base_carter_run.py`:

```python
"""Mission runner - ACCIDENT ARENA (levels_zero2level-style base).

The givens are in the MISSION table below (from
accident_scene/arena/nova_carter_warehouse_arena.yaml): the whole warehouse is
the arena; the robot starts in one corner at START and must reach GOAL in the
opposite corner; static boxes stand in between.

PASS criteria are evaluated by the fixed harness (levels/common/carter_env.py):
  reached_goal      final distance <= position tolerance
                    (and |yaw error| <= yaw tolerance when it is set)
  no_collision      zero chassis contact events (when collision is scored)
  max_time_to_goal  first entry into the goal disc within the bound (when set)
  timeout_s         sim-time budget

ROBOT API available to the controller:
  controller(t, pose, env) is called once per 1/60 s sim step and must
  return (v, w, done):
    t     sim seconds since mission start
    pose  (x, y, yaw) ground-truth world pose of the chassis
    env   harness handle: env.raycast_scan(n_beams=61, fov_deg=180.0,
          z=0.35, max_range=6.0) -> [(bearing_rel_to_heading, distance_m),
          ...] - a planar PhysX ray fan around the current heading;
          distance == max_range means nothing hit on that bearing
    v     forward velocity command [m/s] on /cmd_vel
    w     yaw rate command [rad/s] on /cmd_vel
    done  True ends the mission (harness then stops the robot and evaluates)

The ONLY part meant to be modified is the block marked [EDIT REGION].  It
starts as the levels_zero2level default - no control code, the robot never
moves.  Everything outside it is fixed plumbing.
"""

import math  # noqa: F401  (available to the controller)
import os
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parents[1] / "levels" / "common"))
sys.path.insert(0, str(HERE))
from arena_harness import (  # noqa: E402
    ArenaHarness,
    apply_record_quality,
    follow_camera,
    recording,
    setup_topdown_camera,
)

VARIANT = Path(__file__).stem.replace("_carter_run", "")  # "base" | <model name>
OUT = str(HERE / "results")

# scenario givens (from accident_scene/arena/nova_carter_warehouse_arena.yaml - not part of the answer)
# boxes: x, y = centre; width along X, depth along Y; resting on the floor
MISSION = dict(start_xy_yaw=(-9.0, -10.8, 1.0138),
               goal_xy_yaw=(8.0, 16.5, 1.0138), timeout_s=120.0,
               position_tolerance_m=0.75, yaw_tolerance_rad=0.26,
               max_time_to_goal_s=None, check_collision=True,
               boxes=[
                   {"x": -6.96, "y": -6.77, "width": 1.0, "depth": 1.0, "height": 1.0},  # 00
                   {"x": -2.35, "y": -2.57, "width": 1.0, "depth": 1.0, "height": 1.0},  # 01
                   {"x": -2.29, "y": 0.92, "width": 1.0, "depth": 1.0, "height": 1.0},  # 02
                   {"x": 0.5, "y": 4.2, "width": 5.0, "depth": 0.8, "height": 1.0},  # 03
                   {"x": 2.5, "y": 3.0, "width": 1.0, "depth": 1.6, "height": 0.25},  # 04
                   {"x": 3.9, "y": 4.2, "width": 1.8, "depth": 0.8, "height": 0.2},  # 05
                   {"x": 7.625, "y": 13.4, "width": 3.25, "depth": 1.0, "height": 0.18},  # 06
                   {"x": 1.8, "y": 9.0, "width": 1.0, "depth": 1.0, "height": 1.0},  # 07
                   {"x": 3.4, "y": 13.0, "width": 1.0, "depth": 1.0, "height": 1.0},  # 08
                   {"x": -4.5, "y": 7.5, "width": 1.2, "depth": 1.0, "height": 1.0},  # 09
                   {"x": -1.5, "y": 11.5, "width": 1.0, "depth": 1.2, "height": 1.0},  # 10
                   {"x": 3.0, "y": -7.6, "width": 1.2, "depth": 1.0, "height": 1.0},  # 11
                   {"x": 6.6, "y": -9.4, "width": 1.0, "depth": 1.0, "height": 1.0},  # 12
                   {"x": 0.2, "y": -9.6, "width": 1.2, "depth": 0.8, "height": 0.2},  # 13
               ])
START = MISSION["start_xy_yaw"]  # (x, y, yaw) - available to the controller
GOAL = MISSION["goal_xy_yaw"]    # (x, y, yaw) - available to the controller

# [EDIT REGION] mission controller - modify ONLY this block
# ===========================================================================


def controller(t, pose, env):
    """No control code yet: the robot never moves."""
    return 0.0, 0.0, False


# ========================= [END EDIT REGION] ===============================

h = ArenaHarness(level="accident_arena", variant=VARIANT, out_dir=OUT, **MISSION).boot()

# visualization only (CARTER_RECORD=1): path tracer + an arena camera
ctrl = controller
if recording():
    apply_record_quality()
    if os.environ.get("CARTER_RECORD_VIEW", "topdown") == "follow":
        ctrl = follow_camera(controller, h)
    else:
        # the walled interior incl. walls is ~20.0 m (x) by 30.6 m (y); north to the right
        setup_topdown_camera(h, center_xy=(-0.45, 2.85), view_w=36.4, view_h=20.5)

result = h.run_mission(ctrl, abort_after_collision_s=5.0)
h.close()
sys.exit(0 if result["verdict"] == "pass" else 1)
```
