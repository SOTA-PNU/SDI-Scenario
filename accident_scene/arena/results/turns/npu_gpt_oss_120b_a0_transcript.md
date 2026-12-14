# 턴 프로토콜 기록 — npu_gpt_oss_120b_a0

- 모델: `gpt-oss-120b`  ·  엔드포인트: `http://127.0.0.1:8400/v1`
- 트랙: A  ·  샘플: 0
- 결과: **8회차까지 실패**


---

## 1회차

**보낸 것**: `PROMPT.md`/`PROMPT_B.md` + `base_carter_run.py` (블라인드, 1회차)

**나온 코드** (`npu_gpt_oss_120b_a0_carter_run.py`, EDIT REGION 95줄):

```python
# [EDIT REGION] mission controller - modify ONLY this block
# ===========================================================================


def _wrap_angle(angle):
    """Wrap angle to [-π, π]."""
    while angle > math.pi:
        angle -= 2.0 * math.pi
    while angle < -math.pi:
        angle += 2.0 * math.pi
    return angle


def controller(t, pose, env):
    """
    Simple proportional controller with very light reactive obstacle avoidance.

    * Move toward the goal using a heading error proportional controller.
    * If an obstacle is detected within a short distance in front of the robot,
      turn away from it until the path is clear.
    * Stop and signal ``done`` when the robot is inside the goal disc and
      oriented within the yaw tolerance.
    """
    # ----------------------------------------------------------------------
    # unpack state
    # ----------------------------------------------------------------------
    x, y, yaw = pose
    goal_x, goal_y, goal_yaw = GOAL

    # ----------------------------------------------------------------------
    # termination test
    # ----------------------------------------------------------------------
    dx = goal_x - x
    dy = goal_y - y
    dist_to_goal = math.hypot(dx, dy)
    yaw_error = _wrap_angle(goal_yaw - yaw)

    if (dist_to_goal <= MISSION["position_tolerance_m"] and
            abs(yaw_error) <= MISSION["yaw_tolerance_rad"]):
        # Goal reached – stop and signal completion.
... (55줄 생략)
```

**판정**: **FAIL** · 최종거리 17.0005 m · 충돌 10 · 도달 None s


---

## 2회차

**보낸 것** (대화 3턴, 마지막 사용자 메시지):

```
제출한 코드를 고정 하네스에서 실행했습니다. 판정 결과입니다.

```json
{
  "level": "accident_arena",
  "variant": "npu_gpt_oss_120b_a0",
  "verdict": "fail",
  "goal": {
    "x": 8.0,
    "y": 16.5,
    "yaw": 1.0138
  },
  "criteria": {
    "position_tolerance_m": 0.75,
    "yaw_tolerance_rad": 0.26,
    "max_time_to_goal_s": null,
    "timeout_s": 120.0,
    "no_collision": true
  },
  "oracles": [
    {
      "name": "reached_goal",
      "passed": false,
      "reason": "not_at_goal",
      "detail": "final_dist=17.000m (tol 0.75), yaw_err=0.028rad (tol 0.26)"
    },
    {
      "name": "no_collision",
      "passed": false,
      "reason": "collision",
      "detail": "collision_count=10, partners=['/World/arena_box_01']"
    }
  ],
  "metrics": {
    "time_to_goal_s": null,
    "min_goal_dist_m": 17.2784,
    "final_dist_m": 17.0005,
    "final_yaw_err_rad": 0.0282,
    "final_pose": [
      -0.3268,
      1.6784,
      1.042
    ],
    "collision_count": 10,
    "collision_partners": [
      "/World/arena_box_01"
    ],
    "first_collision_t": 12.433,
    "sim_time_s": 18.433,
    "wall_time_s": 14.1,
    "frames": 1106
  },
  "aborted_after_collision": true,
  "seed": 42
}
```

같은 규칙 그대로, `[EDIT REGION]` 블록을 고쳐 다시 제출하십시오.
```

**생성**: 66.6s · 출력 1928 tok (28.9 tok/s) · 추론 650 tok · 프롬프트 5771 tok · finish=stop · splice 복원

**나온 코드** (`npu_gpt_oss_120b_a0_t2_carter_run.py`, EDIT REGION 116줄):

```python
# [EDIT REGION] mission controller - modify ONLY this block
# ===========================================================================

def _wrap_angle(a):
    """Wrap angle to the interval [-π, π]."""
    while a > math.pi:
        a -= 2.0 * math.pi
    while a < -math.pi:
        a += 2.0 * math.pi
    return a


def controller(t, pose, env):
    """
    Proportional goal‑seeking controller with very lightweight reactive
    obstacle avoidance.

    * Drive toward the goal while keeping a modest forward speed.
    * Scan the 180° fan; if anything is closer than ``SAFE_DIST`` in the
      forward sector, turn toward the side that offers the larger clearance.
    * Stop (and set ``done=True``) when the robot is inside the goal disc and
      its yaw is within the allowed tolerance.
    """
    # ----------------------------------------------------------------------
    # unpack state
    # ----------------------------------------------------------------------
    x, y, yaw = pose
    goal_x, goal_y, goal_yaw = GOAL

    # ----------------------------------------------------------------------
    # termination test
    # ----------------------------------------------------------------------
    dx = goal_x - x
    dy = goal_y - y
    dist_to_goal = math.hypot(dx, dy)
    yaw_err = _wrap_angle(goal_yaw - yaw)

    if (dist_to_goal <= MISSION["position_tolerance_m"]
            and abs(yaw_err) <= MISSION["yaw_tolerance_rad"]):
        # Goal reached – stop and signal completion.
... (76줄 생략)
```

**판정**: **FAIL** · 최종거리 23.9085 m · 충돌 21 · 도달 None s


---

## 3회차

**보낸 것** (대화 5턴, 마지막 사용자 메시지):

```
제출한 코드를 고정 하네스에서 실행했습니다. 판정 결과입니다.

```json
{
  "level": "accident_arena",
  "variant": "npu_gpt_oss_120b_a0_t2",
  "verdict": "fail",
  "goal": {
    "x": 8.0,
    "y": 16.5,
    "yaw": 1.0138
  },
  "criteria": {
    "position_tolerance_m": 0.75,
    "yaw_tolerance_rad": 0.26,
    "max_time_to_goal_s": null,
    "timeout_s": 120.0,
    "no_collision": true
  },
  "oracles": [
    {
      "name": "reached_goal",
      "passed": false,
      "reason": "not_at_goal",
      "detail": "final_dist=23.908m (tol 0.75), yaw_err=0.028rad (tol 0.26)"
    },
    {
      "name": "no_collision",
      "passed": false,
      "reason": "collision",
      "detail": "collision_count=21, partners=['/World/arena_box_00']"
    }
  ],
  "metrics": {
    "time_to_goal_s": null,
    "min_goal_dist_m": 24.0778,
    "final_dist_m": 23.9085,
    "final_yaw_err_rad": 0.0276,
    "final_pose": [
      -4.0661,
      -4.1404,
      1.0414
    ],
    "collision_count": 21,
    "collision_partners": [
      "/World/arena_box_00"
    ],
    "first_collision_t": 7.75,
    "sim_time_s": 13.75,
    "wall_time_s": 11.6,
    "frames": 825
  },
  "aborted_after_collision": true,
  "seed": 42,
  "_wall_s": 32.2
}
```

같은 규칙 그대로, `[EDIT REGION]` 블록을 고쳐 다시 제출하십시오.
```

**생성**: 59.3s · 출력 1873 tok (31.6 tok/s) · 추론 737 tok · 프롬프트 7516 tok · finish=stop · splice 복원

**나온 코드** (`npu_gpt_oss_120b_a0_t3_carter_run.py`, EDIT REGION 135줄):

```python
# [EDIT REGION] mission controller - modify ONLY this block
# ===========================================================================

def _wrap_angle(a):
    """Wrap angle to the interval [-π, π]."""
    while a > math.pi:
        a -= 2.0 * math.pi
    while a < -math.pi:
        a += 2.0 * math.pi
    return a


def controller(t, pose, env):
    """
    Goal‑directed proportional controller with lightweight reactive
    obstacle avoidance and a simple “stuck” detector.

    * Drive toward the goal while turning away from close obstacles.
    * If the robot stays almost motionless for >2 s, spin in place to
      break out of a dead‑lock.
    * Stop when inside the goal disc and yaw is within tolerance.
    """
    # ------------------------------------------------------------------
    # unpack current state
    # ------------------------------------------------------------------
    x, y, yaw = pose
    goal_x, goal_y, goal_yaw = GOAL

    # ------------------------------------------------------------------
    # termination test
    # ------------------------------------------------------------------
    dx = goal_x - x
    dy = goal_y - y
    dist_to_goal = math.hypot(dx, dy)
    yaw_err = _wrap_angle(goal_yaw - yaw)

    if (dist_to_goal <= MISSION["position_tolerance_m"]
            and abs(yaw_err) <= MISSION["yaw_tolerance_rad"]):
        return 0.0, 0.0, True

... (95줄 생략)
```

**판정**: **FAIL** · 최종거리 28.9413 m · 충돌 0 · 도달 None s


---

## 4회차

**보낸 것** (대화 7턴, 마지막 사용자 메시지):

```
제출한 코드를 고정 하네스에서 실행했습니다. 판정 결과입니다.

```json
{
  "level": "accident_arena",
  "variant": "npu_gpt_oss_120b_a0_t3",
  "verdict": "fail",
  "goal": {
    "x": 8.0,
    "y": 16.5,
    "yaw": 1.0138
  },
  "criteria": {
    "position_tolerance_m": 0.75,
    "yaw_tolerance_rad": 0.26,
    "max_time_to_goal_s": null,
    "timeout_s": 120.0,
    "no_collision": true
  },
  "oracles": [
    {
      "name": "reached_goal",
      "passed": false,
      "reason": "timeout",
      "detail": "final_dist=28.941m (tol 0.75), yaw_err=1.421rad (tol 0.26)"
    },
    {
      "name": "no_collision",
      "passed": true,
      "reason": null,
      "detail": "collision_count=0, partners=[]"
    }
  ],
  "metrics": {
    "time_to_goal_s": null,
    "min_goal_dist_m": 28.9412,
    "final_dist_m": 28.9413,
    "final_yaw_err_rad": 1.4212,
    "final_pose": [
      -7.0479,
      -8.2216,
      -0.4074
    ],
    "collision_count": 0,
    "collision_partners": [],
    "first_collision_t": null,
    "sim_time_s": 121.0,
    "wall_time_s": 93.9,
    "frames": 7260
  },
  "aborted_after_collision": false,
  "seed": 42,
  "_wall_s": 115.5
}
```

같은 규칙 그대로, `[EDIT REGION]` 블록을 고쳐 다시 제출하십시오.
```

**생성**: 61.3s · 출력 1931 tok (31.5 tok/s) · 추론 689 tok · 프롬프트 9095 tok · finish=stop · splice 복원

**나온 코드** (`npu_gpt_oss_120b_a0_t4_carter_run.py`, EDIT REGION 130줄):

```python
# [EDIT REGION] mission controller - modify ONLY this block
# ===========================================================================

def _wrap_angle(a):
    """Wrap angle to the interval [-π, π]."""
    while a > math.pi:
        a -= 2.0 * math.pi
    while a < -math.pi:
        a += 2.0 * math.pi
    return a


def controller(t, pose, env):
    """
    Robust proportional controller with a simple potential‑field navigation.

    * Attractive force points toward the goal.
    * Repulsive force pushes away from any obstacle that is closer than
      ``SAFE_DIST`` (≈ 1 m) in the 180° ray‑fan.
    * The summed force is expressed in the robot’s own frame; its bearing
      becomes the angular command.
    * Forward speed is reduced when the robot is not pointing roughly toward
      the resultant direction or when an obstacle is very close ahead.
    * The mission ends when the robot is inside the goal disc **and** its yaw
      error is within the allowed tolerance.
    """
    # ------------------------------------------------------------------
    # unpack current state
    # ------------------------------------------------------------------
    x, y, yaw = pose
    goal_x, goal_y, goal_yaw = GOAL

    # ------------------------------------------------------------------
    # termination test
    # ------------------------------------------------------------------
    dx = goal_x - x
    dy = goal_y - y
    dist_to_goal = math.hypot(dx, dy)
    yaw_err = _wrap_angle(goal_yaw - yaw)

... (90줄 생략)
```

**판정**: **FAIL** · 최종거리 22.9724 m · 충돌 0 · 도달 None s


---

## 5회차

**보낸 것** (대화 9턴, 마지막 사용자 메시지):

```
제출한 코드를 고정 하네스에서 실행했습니다. 판정 결과입니다.

```json
{
  "level": "accident_arena",
  "variant": "npu_gpt_oss_120b_a0_t4",
  "verdict": "fail",
  "goal": {
    "x": 8.0,
    "y": 16.5,
    "yaw": 1.0138
  },
  "criteria": {
    "position_tolerance_m": 0.75,
    "yaw_tolerance_rad": 0.26,
    "max_time_to_goal_s": null,
    "timeout_s": 120.0,
    "no_collision": true
  },
  "oracles": [
    {
      "name": "reached_goal",
      "passed": false,
      "reason": "timeout",
      "detail": "final_dist=22.972m (tol 0.75), yaw_err=1.963rad (tol 0.26)"
    },
    {
      "name": "no_collision",
      "passed": true,
      "reason": null,
      "detail": "collision_count=0, partners=[]"
    }
  ],
  "metrics": {
    "time_to_goal_s": null,
    "min_goal_dist_m": 22.9658,
    "final_dist_m": 22.9724,
    "final_yaw_err_rad": 1.9626,
    "final_pose": [
      -3.1086,
      -3.6079,
      2.9764
    ],
    "collision_count": 0,
    "collision_partners": [],
    "first_collision_t": null,
    "sim_time_s": 121.0,
    "wall_time_s": 96.9,
    "frames": 7260
  },
  "aborted_after_collision": false,
  "seed": 42,
  "_wall_s": 117.8
}
```

같은 규칙 그대로, `[EDIT REGION]` 블록을 고쳐 다시 제출하십시오.
```

**생성**: 62.7s · 출력 2018 tok (32.2 tok/s) · 추론 796 tok · 프롬프트 10780 tok · finish=stop · splice 복원

**나온 코드** (`npu_gpt_oss_120b_a0_t5_carter_run.py`, EDIT REGION 143줄):

```python
# [EDIT REGION] mission controller - modify ONLY this block
# ===========================================================================

def _wrap_angle(a):
    """Wrap angle to the interval [-π, π]."""
    while a > math.pi:
        a -= 2.0 * math.pi
    while a < -math.pi:
        a += 2.0 * math.pi
    return a


def controller(t, pose, env):
    """
    Bug‑style navigation:

    * Drive toward the goal with a proportional heading controller.
    * If an obstacle is detected within a short distance in front,
      turn toward the side that offers the larger clearance.
    * If the robot makes no progress toward the goal for a few seconds,
      spin in place to “unstick” itself.
    * Stop when inside the goal disc **and** the yaw error is within tolerance.
    """
    # ------------------------------------------------------------------
    # unpack current state
    # ------------------------------------------------------------------
    x, y, yaw = pose
    goal_x, goal_y, goal_yaw = GOAL

    # ------------------------------------------------------------------
    # termination test
    # ------------------------------------------------------------------
    dx = goal_x - x
    dy = goal_y - y
    dist_to_goal = math.hypot(dx, dy)
    yaw_err = _wrap_angle(goal_yaw - yaw)

    if (dist_to_goal <= MISSION["position_tolerance_m"]
            and abs(yaw_err) <= MISSION["yaw_tolerance_rad"]):
        return 0.0, 0.0, True
... (103줄 생략)
```

**판정**: **FAIL** · 최종거리 29.7234 m · 충돌 0 · 도달 None s


---

## 6회차

**보낸 것** (대화 11턴, 마지막 사용자 메시지):

```
제출한 코드를 고정 하네스에서 실행했습니다. 판정 결과입니다.

```json
{
  "level": "accident_arena",
  "variant": "npu_gpt_oss_120b_a0_t5",
  "verdict": "fail",
  "goal": {
    "x": 8.0,
    "y": 16.5,
    "yaw": 1.0138
  },
  "criteria": {
    "position_tolerance_m": 0.75,
    "yaw_tolerance_rad": 0.26,
    "max_time_to_goal_s": null,
    "timeout_s": 120.0,
    "no_collision": true
  },
  "oracles": [
    {
      "name": "reached_goal",
      "passed": false,
      "reason": "timeout",
      "detail": "final_dist=29.723m (tol 0.75), yaw_err=1.768rad (tol 0.26)"
    },
    {
      "name": "no_collision",
      "passed": true,
      "reason": null,
      "detail": "collision_count=0, partners=[]"
    }
  ],
  "metrics": {
    "time_to_goal_s": null,
    "min_goal_dist_m": 29.7172,
    "final_dist_m": 29.7234,
    "final_yaw_err_rad": 1.7678,
    "final_pose": [
      -7.721,
      -8.7255,
      2.7816
    ],
    "collision_count": 0,
    "collision_partners": [],
    "first_collision_t": null,
    "sim_time_s": 121.0,
    "wall_time_s": 92.6,
    "frames": 7260
  },
  "aborted_after_collision": false,
  "seed": 42,
  "_wall_s": 113.7
}
```

같은 규칙 그대로, `[EDIT REGION]` 블록을 고쳐 다시 제출하십시오.
```

**생성**: 57.8s · 출력 1851 tok (32.0 tok/s) · 추론 388 tok · 프롬프트 12444 tok · finish=stop · splice 복원

**나온 코드** (`npu_gpt_oss_120b_a0_t6_carter_run.py`, EDIT REGION 162줄):

```python
# [EDIT REGION] mission controller - modify ONLY this block
# ===========================================================================

def _wrap_angle(a):
    """Wrap angle to the interval [-π, π]."""
    while a > math.pi:
        a -= 2.0 * math.pi
    while a < -math.pi:
        a += 2.0 * math.pi
    return a


def controller(t, pose, env):
    """
    Simple bug‑style navigation:

    1. **Go‑to‑goal** – drive toward the goal with a proportional heading
       controller while the way ahead is clear.
    2. **Avoidance** – when something is closer than ``SAFE_DIST`` in the
       forward sector, turn toward the side that offers the larger clearance
       (left/right) and move forward very slowly.
    3. **Unstuck** – if the distance to the goal does not shrink for a few
       seconds, spin in place for a short while to break out of possible loops.
    4. **Terminate** – stop (``done=True``) when inside the goal disc *and* the
       yaw error is within the allowed tolerance.
    """
    # ------------------------------------------------------------------
    # unpack current pose
    # ------------------------------------------------------------------
    x, y, yaw = pose
    goal_x, goal_y, goal_yaw = GOAL

    # ------------------------------------------------------------------
    # termination test
    # ------------------------------------------------------------------
    dx = goal_x - x
    dy = goal_y - y
    dist_to_goal = math.hypot(dx, dy)
    yaw_err = _wrap_angle(goal_yaw - yaw)

... (122줄 생략)
```

**판정**: **FAIL** · 최종거리 25.9896 m · 충돌 170 · 도달 None s


---

## 7회차

**보낸 것** (대화 13턴, 마지막 사용자 메시지):

```
제출한 코드를 고정 하네스에서 실행했습니다. 판정 결과입니다.

```json
{
  "level": "accident_arena",
  "variant": "npu_gpt_oss_120b_a0_t6",
  "verdict": "fail",
  "goal": {
    "x": 8.0,
    "y": 16.5,
    "yaw": 1.0138
  },
  "criteria": {
    "position_tolerance_m": 0.75,
    "yaw_tolerance_rad": 0.26,
    "max_time_to_goal_s": null,
    "timeout_s": 120.0,
    "no_collision": true
  },
  "oracles": [
    {
      "name": "reached_goal",
      "passed": false,
      "reason": "not_at_goal",
      "detail": "final_dist=25.990m (tol 0.75), yaw_err=0.033rad (tol 0.26)"
    },
    {
      "name": "no_collision",
      "passed": false,
      "reason": "collision",
      "detail": "collision_count=170, partners=['/World/arena_box_00']"
    }
  ],
  "metrics": {
    "time_to_goal_s": null,
    "min_goal_dist_m": 26.2673,
    "final_dist_m": 25.9896,
    "final_yaw_err_rad": 0.0332,
    "final_pose": [
      -7.0335,
      -4.7003,
      0.9806
    ],
    "collision_count": 170,
    "collision_partners": [
      "/World/arena_box_00"
    ],
    "first_collision_t": 6.867,
    "sim_time_s": 12.867,
    "wall_time_s": 9.7,
    "frames": 772
  },
  "aborted_after_collision": true,
  "seed": 42,
  "_wall_s": 30.6
}
```

같은 규칙 그대로, `[EDIT REGION]` 블록을 고쳐 다시 제출하십시오.
```

**생성**: 99.0s · 출력 3244 tok (32.8 tok/s) · 추론 1499 tok · 프롬프트 14374 tok · finish=stop · splice 복원

**나온 코드** (`npu_gpt_oss_120b_a0_t7_carter_run.py`, EDIT REGION 182줄):

```python
# [EDIT REGION] mission controller - modify ONLY this block
# ===========================================================================

def _wrap_angle(a):
    """Wrap angle to the interval [-π, π]."""
    while a > math.pi:
        a -= 2.0 * math.pi
    while a < -math.pi:
        a += 2.0 * math.pi
    return a


# ----------------------------------------------------------------------
# Fixed way‑points that steer the robot around every static box.
# The list is expressed in world (x, y) coordinates.
# ----------------------------------------------------------------------
_WAYPOINTS = [
    (-9.0, -2.0),   # north along the western wall
    ( 8.0, -2.0),   # east along the southern floor
    ( 8.0, 10.0),   # north, staying well below the large central box (03)
    ( 6.0, 12.0),   # move left to pass the box at (7.625,13.4)
    ( 8.0, 16.5),   # final goal (x, y) – yaw is handled separately
]
_WP_TOL = 0.5          # meters – distance at which we consider a waypoint reached


def controller(t, pose, env):
    """
    Deterministic waypoint‑following controller with very lightweight
    reactive obstacle avoidance.

    * The robot follows the hard‑coded way‑points in ``_WAYPOINTS``.
    * When an obstacle is closer than ``SAFE_DIST`` directly ahead,
      the robot turns toward the side that offers the larger clearance.
    * If the distance to the current waypoint does not shrink for a few
      seconds, the robot spins in place to get out of a possible dead‑lock.
    * The mission ends when the robot is inside the goal disc *and* its yaw
      error is within the allowed tolerance.
    """
    # ------------------------------------------------------------------
... (142줄 생략)
```

**판정**: **FAIL** · 최종거리 26.8333 m · 충돌 0 · 도달 None s


---

## 8회차

**보낸 것** (대화 13턴, 마지막 사용자 메시지):

```
제출한 코드를 고정 하네스에서 실행했습니다. 판정 결과입니다.

```json
{
  "level": "accident_arena",
  "variant": "npu_gpt_oss_120b_a0_t7",
  "verdict": "fail",
  "goal": {
    "x": 8.0,
    "y": 16.5,
    "yaw": 1.0138
  },
  "criteria": {
    "position_tolerance_m": 0.75,
    "yaw_tolerance_rad": 0.26,
    "max_time_to_goal_s": null,
    "timeout_s": 120.0,
    "no_collision": true
  },
  "oracles": [
    {
      "name": "reached_goal",
      "passed": false,
      "reason": "timeout",
      "detail": "final_dist=26.833m (tol 0.75), yaw_err=0.874rad (tol 0.26)"
    },
    {
      "name": "no_collision",
      "passed": true,
      "reason": null,
      "detail": "collision_count=0, partners=[]"
    }
  ],
  "metrics": {
    "time_to_goal_s": null,
    "min_goal_dist_m": 26.7646,
    "final_dist_m": 26.8333,
    "final_yaw_err_rad": 0.8744,
    "final_pose": [
      -9.3339,
      -3.9832,
      1.8882
    ],
    "collision_count": 0,
    "collision_partners": [],
    "first_collision_t": null,
    "sim_time_s": 121.0,
    "wall_time_s": 108.6,
    "frames": 7260
  },
  "aborted_after_collision": false,
  "seed": 42,
  "_wall_s": 129.2
}
```

같은 규칙 그대로, `[EDIT REGION]` 블록을 고쳐 다시 제출하십시오.
```

> 컨텍스트 한도로 오래된 교환 1건을 잘랐습니다.

**생성**: 72.9s · 출력 2091 tok (28.7 tok/s) · 추론 452 tok · 프롬프트 13477 tok · finish=stop · splice 복원

**나온 코드** (`npu_gpt_oss_120b_a0_t8_carter_run.py`, EDIT REGION 188줄):

```python
# [EDIT REGION] mission controller - modify ONLY this block
# ===========================================================================

def _wrap_angle(a):
    """Wrap angle to the interval [-π, π]."""
    while a > math.pi:
        a -= 2.0 * math.pi
    while a < -math.pi:
        a += 2.0 * math.pi
    return a


# ----------------------------------------------------------------------
# Persistent state (stored on the function object)
# ----------------------------------------------------------------------
def _init_state():
    """Initialise attributes the first time the controller is called."""
    controller.last_t = 0.0
    controller.last_goal_dist = None
    controller.stuck_time = 0.0
    controller.spin_time = 0.0
    controller.in_spin = False


def controller(t, pose, env):
    """
    Deterministic potential‑field controller.

    * Attractive force points toward the goal.
    * Repulsive force pushes away from any obstacle that is closer than
      ``SAFE_DIST`` (≈ 1.5 m) in the 180° ray‑fan.
    * If the distance to the goal does not shrink for a few seconds the
      robot spins in place to get out of a possible dead‑lock.
    * The mission ends when the robot is inside the goal disc *and* its yaw
      error is within the allowed tolerance.
    """
    # ------------------------------------------------------------------
    # initialise persistent attributes on first call
    # ------------------------------------------------------------------
    if not hasattr(controller, "last_t"):
... (148줄 생략)
```

**판정**: **FAIL** · 최종거리 28.6962 m · 충돌 213 · 도달 None s

