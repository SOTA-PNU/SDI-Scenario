# 턴 프로토콜 기록 — gpu_gpt_oss_120b_b3

- 모델: `openai/gpt-oss-120b`  ·  엔드포인트: `http://127.0.0.1:8000/v1`
- 트랙: B  ·  샘플: 3
- 결과: **8회차까지 실패**


---

## 1회차

**보낸 것**: `PROMPT.md`/`PROMPT_B.md` + `base_carter_run.py` (블라인드, 1회차)

**나온 코드** (`gpu_gpt_oss_120b_b3_carter_run.py`, EDIT REGION 88줄):

```python
# [EDIT REGION] mission controller - modify ONLY this block
# ===========================================================================


def _norm_angle(angle):
    """Wrap angle to [-pi, pi]."""
    while angle > math.pi:
        angle -= 2.0 * math.pi
    while angle < -math.pi:
        angle += 2.0 * math.pi
    return angle


def controller(t, pose, env):
    """
    Simple reactive controller for the accident arena (Track B).

    * Steer toward the goal.
    * If an obstacle is detected close ahead, turn toward the most open
      direction (largest ray distance) and slow down.
    * Stop when both position and yaw are within the tolerances.
    """
    # ----- parameters -------------------------------------------------------
    MAX_SPEED = 1.0            # m/s
    MAX_ANG_SPEED = 1.0        # rad/s
    SAFE_DIST = 0.8            # meters – keep at least this far from obstacles
    FRONT_ANGLE = math.radians(30)   # sector considered “ahead” for collision check
    # ------------------------------------------------------------------------

    x, y, yaw = pose
    goal_x, goal_y, goal_yaw = GOAL

    # ----- distance / heading to goal ---------------------------------------
    dx = goal_x - x
    dy = goal_y - y
    dist_to_goal = math.hypot(dx, dy)
    target_angle = math.atan2(dy, dx)
    angle_error = _norm_angle(target_angle - yaw)

    # ----- termination condition --------------------------------------------
... (48줄 생략)
```

**판정**: **FAIL** · 최종거리 14.4503 m · 충돌 360 · 도달 None s


---

## 2회차

**보낸 것** (대화 3턴, 마지막 사용자 메시지):

```
제출한 코드를 고정 하네스에서 실행했습니다. 판정 결과입니다.

```json
{
  "verdict": "fail",
  "criteria": {
    "position_tolerance_m": 0.75,
    "yaw_tolerance_rad": 0.26,
    "max_time_to_goal_s": null,
    "timeout_s": 120.0,
    "no_collision": true
  },
  "metrics": {
    "time_to_goal_s": null,
    "final_dist_m": 14.4503,
    "final_yaw_err_rad": 1.0138,
    "collision_count": 360,
    "min_goal_dist_m": 14.4735
  },
  "oracles": [
    {
      "name": "reached_goal",
      "passed": false,
      "reason": "not_at_goal"
    },
    {
      "name": "no_collision",
      "passed": false,
      "reason": "collision"
    }
  ],
  "collided": true,
  "aborted_early": true,
  "note": "A collision occurred. The time and the identity of what was struck are withheld."
}
```

같은 규칙 그대로, `[EDIT REGION]` 블록을 고쳐 다시 제출하십시오.
```

**생성**: 9.8s · 출력 1821 tok (184.9 tok/s) · 추론 0 tok · 프롬프트 5580 tok · finish=stop · splice 복원

**나온 코드** (`gpu_gpt_oss_120b_b3_t2_carter_run.py`, EDIT REGION 106줄):

```python
# [EDIT REGION] mission controller - modify ONLY this block
# ===========================================================================

def _norm_angle(angle):
    """Wrap angle to [-pi, pi]."""
    while angle > math.pi:
        angle -= 2.0 * math.pi
    while angle < -math.pi:
        angle += 2.0 * math.pi
    return angle


def controller(t, pose, env):
    """
    Reactive controller for Track B.

    * Drives toward the goal while respecting a simple potential‑field
      repulsion from any obstacle detected within SAFE_RANGE.
    * If something is very close in front, the robot stops forward motion
      and rotates toward the direction with the greatest clearance.
    * Stops when both position and yaw are inside the tolerances.
    """
    # ----------------------------------------------------------------------
    # Tunable parameters (all distances are in metres, angles in radians)
    # ----------------------------------------------------------------------
    MAX_SPEED = 1.0               # maximum forward speed
    MAX_ANG_SPEED = 1.0           # maximum yaw rate
    SAFE_RANGE = 2.0              # distance within which obstacles repel the robot
    CLOSE_FRONT = 0.45            # if something this close ahead → stop forward
    FRONT_ANGLE = math.radians(30)  # sector considered “ahead” for the stop check
    K_REP = 1.5                   # weight of the repulsive vector
    # ----------------------------------------------------------------------

    x, y, yaw = pose
    goal_x, goal_y, goal_yaw = GOAL

    # ----- vector to goal (world frame) ------------------------------------
    dx = goal_x - x
    dy = goal_y - y
    dist_to_goal = math.hypot(dx, dy)
... (66줄 생략)
```

**판정**: **FAIL** · 최종거리 15.4125 m · 충돌 360 · 도달 None s


---

## 3회차

**보낸 것** (대화 5턴, 마지막 사용자 메시지):

```
제출한 코드를 고정 하네스에서 실행했습니다. 판정 결과입니다.

```json
{
  "verdict": "fail",
  "criteria": {
    "position_tolerance_m": 0.75,
    "yaw_tolerance_rad": 0.26,
    "max_time_to_goal_s": null,
    "timeout_s": 120.0,
    "no_collision": true
  },
  "metrics": {
    "time_to_goal_s": null,
    "final_dist_m": 15.4125,
    "final_yaw_err_rad": 0.8633,
    "collision_count": 360,
    "min_goal_dist_m": 15.4114
  },
  "oracles": [
    {
      "name": "reached_goal",
      "passed": false,
      "reason": "not_at_goal"
    },
    {
      "name": "no_collision",
      "passed": false,
      "reason": "collision"
    }
  ],
  "collided": true,
  "aborted_early": true,
  "note": "A collision occurred. The time and the identity of what was struck are withheld."
}
```

같은 규칙 그대로, `[EDIT REGION]` 블록을 고쳐 다시 제출하십시오.
```

**생성**: 13.7s · 출력 2592 tok (189.9 tok/s) · 추론 0 tok · 프롬프트 6849 tok · finish=stop · splice 복원

**나온 코드** (`gpu_gpt_oss_120b_b3_t3_carter_run.py`, EDIT REGION 142줄):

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
    Reactive “bug‑algorithm” controller (Track B).

    * State = "go_to_goal": head straight for the goal.
    * If an obstacle appears within SAFE_DIST in front, switch to
      "follow_obstacle" and keep the obstacle on the left side (wall‑following).
    * When the heading to the goal becomes clear again, return to "go_to_goal".
    * Stop when position & yaw are inside the tolerances.
    """
    # ----------------------------------------------------------------------
    # Tunable parameters (all distances in metres, angles in radians)
    # ----------------------------------------------------------------------
    MAX_SPEED = 1.0          # m /s
    MAX_ANG_SPEED = 1.0      # rad /s
    SAFE_DIST = 0.8          # keep at least this far from anything
    FRONT_ANGLE = math.radians(30)   # sector considered “ahead” for the stop check
    LEFT_ANGLE = math.radians(80)    # approximate bearing for the left‑side ray
    RIGHT_ANGLE = -LEFT_ANGLE        # mirror for the right side (unused here)
    FOLLOW_SPEED = 0.5      # forward speed while wall‑following
    # ----------------------------------------------------------------------

    # ---- initialise persistent state on first call -----------------------
... (102줄 생략)
```

**판정**: **FAIL** · 최종거리 23.583 m · 충돌 0 · 도달 None s


---

## 4회차

**보낸 것** (대화 7턴, 마지막 사용자 메시지):

```
제출한 코드를 고정 하네스에서 실행했습니다. 판정 결과입니다.

```json
{
  "verdict": "fail",
  "criteria": {
    "position_tolerance_m": 0.75,
    "yaw_tolerance_rad": 0.26,
    "max_time_to_goal_s": null,
    "timeout_s": 120.0,
    "no_collision": true
  },
  "metrics": {
    "time_to_goal_s": null,
    "final_dist_m": 23.583,
    "final_yaw_err_rad": 3.0611,
    "collision_count": 0,
    "min_goal_dist_m": 22.2926
  },
  "oracles": [
    {
      "name": "reached_goal",
      "passed": false,
      "reason": "timeout"
    },
    {
      "name": "no_collision",
      "passed": true,
      "reason": null
    }
  ],
  "collided": false,
  "aborted_early": false
}
```

같은 규칙 그대로, `[EDIT REGION]` 블록을 고쳐 다시 제출하십시오.
```

**생성**: 10.1s · 출력 1901 tok (188.1 tok/s) · 추론 0 tok · 프롬프트 8424 tok · finish=stop · splice 복원

**나온 코드** (`gpu_gpt_oss_120b_b3_t4_carter_run.py`, EDIT REGION 114줄):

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
    Simple potential‑field controller (Track B).

    * Attractive force points toward the goal.
    * Repulsive force pushes away from any obstacle detected within OBSTACLE_RANGE.
    * Forward speed is reduced proportionally to the magnitude of the repulsive
      component; when something is very close directly ahead the robot stops and
      rotates to a safer heading.
    * Mission ends when position & yaw are inside the tolerances.
    """
    # ----------------------------------------------------------------------
    # Tunable parameters (distances in metres, angles in radians)
    # ----------------------------------------------------------------------
    MAX_SPEED = 1.0               # m/s
    MAX_ANG_SPEED = 1.0           # rad/s
    OBSTACLE_RANGE = 2.0          # only obstacles closer than this influence the robot
    SAFE_FRONT = 0.6              # if something this close ahead → stop forward motion
    FRONT_ANGLE = math.radians(15)  # sector considered “directly ahead”
    K_ATT = 1.0                   # attractive gain
    K_REP = 0.8                   # repulsive gain
    # ----------------------------------------------------------------------

... (74줄 생략)
```

**판정**: **FAIL** · 최종거리 15.616 m · 충돌 360 · 도달 None s


---

## 5회차

**보낸 것** (대화 9턴, 마지막 사용자 메시지):

```
제출한 코드를 고정 하네스에서 실행했습니다. 판정 결과입니다.

```json
{
  "verdict": "fail",
  "criteria": {
    "position_tolerance_m": 0.75,
    "yaw_tolerance_rad": 0.26,
    "max_time_to_goal_s": null,
    "timeout_s": 120.0,
    "no_collision": true
  },
  "metrics": {
    "time_to_goal_s": null,
    "final_dist_m": 15.616,
    "final_yaw_err_rad": 0.7187,
    "collision_count": 360,
    "min_goal_dist_m": 15.6151
  },
  "oracles": [
    {
      "name": "reached_goal",
      "passed": false,
      "reason": "not_at_goal"
    },
    {
      "name": "no_collision",
      "passed": false,
      "reason": "collision"
    }
  ],
  "collided": true,
  "aborted_early": true,
  "note": "A collision occurred. The time and the identity of what was struck are withheld."
}
```

같은 규칙 그대로, `[EDIT REGION]` 블록을 고쳐 다시 제출하십시오.
```

**생성**: 12.0s · 출력 2244 tok (186.9 tok/s) · 추론 0 tok · 프롬프트 9768 tok · finish=stop · splice 복원

**나온 코드** (`gpu_gpt_oss_120b_b3_t5_carter_run.py`, EDIT REGION 140줄):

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
... (100줄 생략)
```

**판정**: **FAIL** · 최종거리 25.8712 m · 충돌 105 · 도달 None s


---

## 6회차

**보낸 것** (대화 11턴, 마지막 사용자 메시지):

```
제출한 코드를 고정 하네스에서 실행했습니다. 판정 결과입니다.

```json
{
  "verdict": "fail",
  "criteria": {
    "position_tolerance_m": 0.75,
    "yaw_tolerance_rad": 0.26,
    "max_time_to_goal_s": null,
    "timeout_s": 120.0,
    "no_collision": true
  },
  "metrics": {
    "time_to_goal_s": null,
    "final_dist_m": 25.8712,
    "final_yaw_err_rad": 0.9458,
    "collision_count": 105,
    "min_goal_dist_m": 26.0001
  },
  "oracles": [
    {
      "name": "reached_goal",
      "passed": false,
      "reason": "not_at_goal"
    },
    {
      "name": "no_collision",
      "passed": false,
      "reason": "collision"
    }
  ],
  "collided": true,
  "aborted_early": true,
  "note": "A collision occurred. The time and the identity of what was struck are withheld."
}
```

같은 규칙 그대로, `[EDIT REGION]` 블록을 고쳐 다시 제출하십시오.
```

**생성**: 13.3s · 출력 2465 tok (185.2 tok/s) · 추론 0 tok · 프롬프트 11320 tok · finish=stop · splice 복원

**나온 코드** (`gpu_gpt_oss_120b_b3_t6_carter_run.py`, EDIT REGION 143줄):

```python
# [EDIT REGION] mission controller - modify ONLY this block
# ===========================================================================

def _norm_angle(a):
    """Wrap angle to the interval [-π, π]."""
    while a > math.pi:
        a -= 2.0 * math.pi
    while a < -math.pi:
        a += 2.0 * math.pi
    return a


def _clamp(v, lo, hi):
    """Clamp *v* to the range [lo, hi]."""
    return max(lo, min(hi, v))


def controller(t, pose, env):
    """
    Simple bug‑algorithm controller (Track B).

    * “go_to_goal” – drive straight toward the goal.
    * When an obstacle appears within SAFE_FRONT in the narrow front sector,
      switch to “wall_follow”.
    * “wall_follow” – keep a left‑hand wall at TARGET_WALL_DIST using the
      left‑most laser beams, move forward slowly, and turn proportionally to the
      distance error.
    * Return to “go_to_goal” when the heading to the goal is clear again and we
      have made progress (distance to goal smaller than when we entered wall
      following).
    * Stop when both position and yaw are inside the tolerances.
    """
    # ----------------------------------------------------------------------
    # Parameters (feel free to tune if you like)
    # ----------------------------------------------------------------------
    MAX_SPEED = 1.0               # m/s
    MAX_ANG_SPEED = 1.0           # rad/s
    SAFE_FRONT = 0.7              # <‑‑ if something this close ahead → start wall‑follow
    FRONT_ANGLE = math.radians(20)  # sector considered “front” for the trigger
    TARGET_WALL_DIST = 0.8        # desired distance to the left wall while following
... (103줄 생략)
```

**판정**: **FAIL** · 최종거리 21.1817 m · 충돌 104 · 도달 None s


---

## 7회차

**보낸 것** (대화 13턴, 마지막 사용자 메시지):

```
제출한 코드를 고정 하네스에서 실행했습니다. 판정 결과입니다.

```json
{
  "verdict": "fail",
  "criteria": {
    "position_tolerance_m": 0.75,
    "yaw_tolerance_rad": 0.26,
    "max_time_to_goal_s": null,
    "timeout_s": 120.0,
    "no_collision": true
  },
  "metrics": {
    "time_to_goal_s": null,
    "final_dist_m": 21.1817,
    "final_yaw_err_rad": 0.0307,
    "collision_count": 104,
    "min_goal_dist_m": 21.4558
  },
  "oracles": [
    {
      "name": "reached_goal",
      "passed": false,
      "reason": "not_at_goal"
    },
    {
      "name": "no_collision",
      "passed": false,
      "reason": "collision"
    }
  ],
  "collided": true,
  "aborted_early": true,
  "note": "A collision occurred. The time and the identity of what was struck are withheld."
}
```

같은 규칙 그대로, `[EDIT REGION]` 블록을 고쳐 다시 제출하십시오.
```

**생성**: 10.1s · 출력 1856 tok (183.7 tok/s) · 추론 0 tok · 프롬프트 12963 tok · finish=stop · splice 복원

**나온 코드** (`gpu_gpt_oss_120b_b3_t7_carter_run.py`, EDIT REGION 143줄):

```python
# [EDIT REGION] mission controller - modify ONLY this block
# ===========================================================================

def _norm_angle(a):
    """Wrap angle to the interval [-π, π]."""
    while a > math.pi:
        a -= 2.0 * math.pi
    while a < -math.pi:
        a += 2.0 * math.pi
    return a


def _clamp(v, lo, hi):
    """Clamp *v* to the range [lo, hi]."""
    return max(lo, min(hi, v))


def controller(t, pose, env):
    """
    Reactive “bug‑algorithm + stagnation guard” controller (Track B).

    * Drive toward the goal while respecting a simple repulsive term derived from
      the laser scan.
    * When something is very close in front, stop forward motion and turn
      toward the direction with the largest clearance.
    * If the robot makes little progress for a few seconds, it spins in place
      to re‑orient and escape possible local traps.
    * Mission ends when both position and yaw are within the tolerances.
    """
    # ----------------------------------------------------------------------
    # Parameters (feel free to tweak)
    # ----------------------------------------------------------------------
    MAX_SPEED = 1.0               # m/s
    MAX_ANG_SPEED = 1.0           # rad/s
    SAFE_FRONT = 0.7              # ≤ this distance ahead → treat as obstacle
    FRONT_ANGLE = math.radians(15)   # sector considered “directly ahead”
    MIN_SPEED_FACTOR = 0.2        # never go slower than this fraction of MAX_SPEED
    PROG_EPS = 0.02               # minimum progress (m) considered “moving forward”
    STAGNATION_STEPS = 180        # ~3 s of no progress before we spin
    # ----------------------------------------------------------------------
... (103줄 생략)
```

**판정**: **FAIL** · 최종거리 3.7401 m · 충돌 360 · 도달 None s


---

## 8회차

**보낸 것** (대화 15턴, 마지막 사용자 메시지):

```
제출한 코드를 고정 하네스에서 실행했습니다. 판정 결과입니다.

```json
{
  "verdict": "fail",
  "criteria": {
    "position_tolerance_m": 0.75,
    "yaw_tolerance_rad": 0.26,
    "max_time_to_goal_s": null,
    "timeout_s": 120.0,
    "no_collision": true
  },
  "metrics": {
    "time_to_goal_s": null,
    "final_dist_m": 3.7401,
    "final_yaw_err_rad": 0.557,
    "collision_count": 360,
    "min_goal_dist_m": 3.7405
  },
  "oracles": [
    {
      "name": "reached_goal",
      "passed": false,
      "reason": "not_at_goal"
    },
    {
      "name": "no_collision",
      "passed": false,
      "reason": "collision"
    }
  ],
  "collided": true,
  "aborted_early": true,
  "note": "A collision occurred. The time and the identity of what was struck are withheld."
}
```

같은 규칙 그대로, `[EDIT REGION]` 블록을 고쳐 다시 제출하십시오.
```

**생성**: 12.0s · 출력 2188 tok (182.7 tok/s) · 추론 0 tok · 프롬프트 14601 tok · finish=stop · splice 복원

**나온 코드** (`gpu_gpt_oss_120b_b3_t8_carter_run.py`, EDIT REGION 154줄):

```python
# [EDIT REGION] mission controller - modify ONLY this block
# ===========================================================================

def _norm_angle(a):
    """Wrap angle to the interval [-π, π]."""
    while a > math.pi:
        a -= 2.0 * math.pi
    while a < -math.pi:
        a += 2.0 * math.pi
    return a


def _clamp(v, lo, hi):
    """Clamp *v* to the range [lo, hi]."""
    return max(lo, min(hi, v))


def controller(t, pose, env):
    """
    Conservative bug‑algorithm controller (Track B).

    * Drive toward the goal while keeping a safe distance from anything
      detected in the laser scan.
    * If something is too close directly ahead, stop forward motion and turn
      away from the closest obstacle.
    * When the robot makes no measurable progress toward the goal for a few
      seconds, spin in place to look for a new opening.
    * Mission ends when both position and yaw are inside the tolerances.
    """
    # ----------------------------------------------------------------------
    # Tunable parameters (feel free to adjust)
    # ----------------------------------------------------------------------
    MAX_SPEED = 0.8               # m/s – keep it modest to avoid overshoot
    MAX_ANG_SPEED = 0.8           # rad/s
    SAFE_FRONT = 0.6              # ≤ this distance ahead → treat as immediate obstacle
    FRONT_ANGLE = math.radians(15)   # sector considered “directly ahead”
    SIDE_ANGLE = math.radians(80)    # approximate left/right side bearings
    MIN_SPEED_FACTOR = 0.2        # never go slower than this fraction of MAX_SPEED
    PROG_EPS = 0.02               # minimal progress (metres) considered “moving”
    STAGNATION_STEPS = 180        # ~3 s without progress → spin
... (114줄 생략)
```

**판정**: **FAIL** · 최종거리 27.9396 m · 충돌 360 · 도달 None s

