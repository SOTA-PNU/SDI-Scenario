# 턴 프로토콜 기록 — gpu_gpt_oss_120b_a4

- 모델: `openai/gpt-oss-120b`  ·  엔드포인트: `http://127.0.0.1:8000/v1`
- 트랙: A  ·  샘플: 4
- 결과: **5회차에 통과**


---

## 1회차

**보낸 것**: `PROMPT.md`/`PROMPT_B.md` + `base_carter_run.py` (블라인드, 1회차)

**나온 코드** (`gpu_gpt_oss_120b_a4_carter_run.py`, EDIT REGION 102줄):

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
    Simple reactive controller.

    * Drives toward the goal using a proportional heading controller.
    * Uses the forward 180° ray‑scan to generate a repulsive angular bias
      when an obstacle is within a safety distance.
    * Stops and reports success when position and yaw are inside the tolerances.
    """
    # ----------------------------------------------------------------------
    # Parameters (tuned heuristically, but deterministic)
    # ----------------------------------------------------------------------
    MAX_SPEED = 1.0                # m/s
    MAX_TURN = 1.0                 # rad/s
    GOAL_KP = 1.5                  # proportional gain for heading to goal
    AVOID_KP = 2.0                 # gain for obstacle avoidance bias
    SAFE_DIST = 1.5                # meters – start reacting inside this range
    CRITICAL_DIST = 0.8            # meters – stop forward motion if closer

    # ----------------------------------------------------------------------
    # Unpack pose and goal
    # ----------------------------------------------------------------------
    x, y, yaw = pose
    goal_x, goal_y, goal_yaw = GOAL

    # Distance and bearing to the goal (world frame)
    dx = goal_x - x
... (62줄 생략)
```

**판정**: **FAIL** · 최종거리 4.0471 m · 충돌 360 · 도달 None s


---

## 2회차

**보낸 것** (대화 3턴, 마지막 사용자 메시지):

```
제출한 코드를 고정 하네스에서 실행했습니다. 판정 결과입니다.

```json
{
  "level": "accident_arena",
  "variant": "gpu_gpt_oss_120b_a4",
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
      "detail": "final_dist=4.047m (tol 0.75), yaw_err=0.782rad (tol 0.26)"
    },
    {
      "name": "no_collision",
      "passed": false,
      "reason": "collision",
      "detail": "collision_count=360, partners=['/World/arena_box_06']"
    }
  ],
  "metrics": {
    "time_to_goal_s": null,
    "min_goal_dist_m": 4.0431,
    "final_dist_m": 4.0471,
    "final_yaw_err_rad": 0.7817,
    "final_pose": [
      5.9019,
      13.0392,
      0.2321
    ],
    "collision_count": 360,
    "collision_partners": [
      "/World/arena_box_06"
    ],
    "first_collision_t": 51.433,
    "sim_time_s": 57.433,
    "wall_time_s": 49.2,
    "frames": 3446
  },
  "aborted_after_collision": true,
  "seed": 42
}
```

같은 규칙 그대로, `[EDIT REGION]` 블록을 고쳐 다시 제출하십시오.
```

**생성**: 9.7s · 출력 1815 tok (187.4 tok/s) · 추론 0 tok · 프롬프트 5570 tok · finish=stop · splice 복원

**나온 코드** (`gpu_gpt_oss_120b_a4_t2_carter_run.py`, EDIT REGION 125줄):

```python
# [EDIT REGION] mission controller - modify ONLY this block
# ===========================================================================

def _wrap_angle(angle):
    """Wrap angle to the interval [-π, π]."""
    while angle > math.pi:
        angle -= 2.0 * math.pi
    while angle < -math.pi:
        angle += 2.0 * math.pi
    return angle


def _min_dist_in_range(scan, low, high):
    """
    Return the smallest distance reported by the scan for bearings in
    [low, high].  If no beam falls in the interval, return the max range (6.0).
    """
    best = 6.0
    for bearing, dist in scan:
        if low <= bearing <= high and dist < best:
            best = dist
    return best


def controller(t, pose, env):
    """
    Reactive controller that

    1. Drives toward the goal with a proportional heading controller.
    2. Uses the 180° ray‑scan to avoid obstacles:
       * If something is directly ahead, turn toward the side with more
         clearance.
       * Otherwise adds a gentle repulsive bias proportional to the inverse
         distance of nearby obstacles.
    3. Stops when position and yaw are inside the tolerances.
    """
    # ----------------------------------------------------------------------
    # Tunable constants (kept deterministic)
    # ----------------------------------------------------------------------
    MAX_SPEED = 1.0                # m/s
... (85줄 생략)
```

**판정**: **FAIL** · 최종거리 4.106 m · 충돌 360 · 도달 None s


---

## 3회차

**보낸 것** (대화 5턴, 마지막 사용자 메시지):

```
제출한 코드를 고정 하네스에서 실행했습니다. 판정 결과입니다.

```json
{
  "level": "accident_arena",
  "variant": "gpu_gpt_oss_120b_a4_t2",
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
      "detail": "final_dist=4.106m (tol 0.75), yaw_err=0.749rad (tol 0.26)"
    },
    {
      "name": "no_collision",
      "passed": false,
      "reason": "collision",
      "detail": "collision_count=360, partners=['/World/arena_box_06']"
    }
  ],
  "metrics": {
    "time_to_goal_s": null,
    "min_goal_dist_m": 4.1028,
    "final_dist_m": 4.106,
    "final_yaw_err_rad": 0.7489,
    "final_pose": [
      5.9022,
      12.9704,
      0.2649
    ],
    "collision_count": 360,
    "collision_partners": [
      "/World/arena_box_06"
    ],
    "first_collision_t": 47.217,
    "sim_time_s": 53.217,
    "wall_time_s": 41.2,
    "frames": 3193
  },
  "aborted_after_collision": true,
  "seed": 42,
  "_wall_s": 62.2
}
```

같은 규칙 그대로, `[EDIT REGION]` 블록을 고쳐 다시 제출하십시오.
```

**생성**: 11.7s · 출력 2214 tok (189.3 tok/s) · 추론 0 tok · 프롬프트 7154 tok · finish=stop · splice 복원

**나온 코드** (`gpu_gpt_oss_120b_a4_t3_carter_run.py`, EDIT REGION 164줄):

```python
# [EDIT REGION] mission controller - modify ONLY this block
# ===========================================================================

def _wrap_angle(angle):
    """Wrap angle into the interval [-π, π]."""
    while angle > math.pi:
        angle -= 2.0 * math.pi
    while angle < -math.pi:
        angle += 2.0 * math.pi
    return angle


def _min_dist_in_range(scan, low, high):
    """
    Return the smallest distance reported by the scan for bearings in
    [low, high].  If no beam falls in the interval, return the max range (6.0).
    """
    best = 6.0
    for bearing, dist in scan:
        if low <= bearing <= high and dist < best:
            best = dist
    return best


def controller(t, pose, env):
    """
    Reactive controller with a simple waypoint‑detour around the large
    obstacle (arena_box_06).

    Strategy
    --------
    1. Primary goal is the mission GOAL.
    2. When the robot is approaching the region of box_06 we switch to a
       temporary sub‑goal located on the left side of the box (with a safety
       margin).  After the sub‑goal is passed we revert to the true goal.
    3. A proportional heading controller steers toward the current target.
    4. A 180° ray‑scan produces a repulsive angular bias; the bias is stronger
       than before (higher gain, shorter safe distance) to keep the robot from
       touching any static box.
    5. Forward speed is reduced when a large turn is required or when we are
... (124줄 생략)
```

**판정**: **FAIL** · 최종거리 3.9825 m · 충돌 0 · 도달 None s


---

## 4회차

**보낸 것** (대화 7턴, 마지막 사용자 메시지):

```
제출한 코드를 고정 하네스에서 실행했습니다. 판정 결과입니다.

```json
{
  "level": "accident_arena",
  "variant": "gpu_gpt_oss_120b_a4_t3",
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
      "detail": "final_dist=3.983m (tol 0.75), yaw_err=0.881rad (tol 0.26)"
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
    "min_goal_dist_m": 3.9813,
    "final_dist_m": 3.9825,
    "final_yaw_err_rad": 0.8814,
    "final_pose": [
      5.5001,
      13.3998,
      1.8952
    ],
    "collision_count": 0,
    "collision_partners": [],
    "first_collision_t": null,
    "sim_time_s": 121.0,
    "wall_time_s": 92.7,
    "frames": 7260
  },
  "aborted_after_collision": false,
  "seed": 42,
  "_wall_s": 113.5
}
```

같은 규칙 그대로, `[EDIT REGION]` 블록을 고쳐 다시 제출하십시오.
```

**생성**: 11.9s · 출력 2234 tok (187.1 tok/s) · 추론 0 tok · 프롬프트 9258 tok · finish=stop · splice 복원

**나온 코드** (`gpu_gpt_oss_120b_a4_t4_carter_run.py`, EDIT REGION 163줄):

```python
# [EDIT REGION] mission controller - modify ONLY this block
# ===========================================================================

def _wrap_angle(angle):
    """Wrap angle into the interval [-π, π]."""
    while angle > math.pi:
        angle -= 2.0 * math.pi
    while angle < -math.pi:
        angle += 2.0 * math.pi
    return angle


def _min_dist_in_range(scan, low, high):
    """
    Return the smallest distance reported by the scan for bearings in
    [low, high].  If no beam falls in the interval, return the max range (6.0).
    """
    best = 6.0
    for bearing, dist in scan:
        if low <= bearing <= high and dist < best:
            best = dist
    return best


def controller(t, pose, env):
    """
    Deterministic waypoint‑based controller.

    The arena contains a large box (arena_box_06) that blocks a straight line
    from the start to the goal.  The controller therefore follows a three‑step
    plan:

    1. Go to a waypoint on the **left** side of the box.
    2. Move **above** the box.
    3. Head for the final GOAL.

    While travelling it applies a proportional heading controller and a
    repulsive bias derived from the 180° ray‑scan to avoid any other obstacle.
    An emergency stop is performed if something gets closer than CRITICAL_DIST.
    """
... (123줄 생략)
```

**판정**: **FAIL** · 최종거리 0.0008 m · 충돌 0 · 도달 56.417 s


---

## 5회차

**보낸 것** (대화 9턴, 마지막 사용자 메시지):

```
제출한 코드를 고정 하네스에서 실행했습니다. 판정 결과입니다.

```json
{
  "level": "accident_arena",
  "variant": "gpu_gpt_oss_120b_a4_t4",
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
      "reason": "yaw_misaligned",
      "detail": "final_dist=0.001m (tol 0.75), yaw_err=2.446rad (tol 0.26)"
    },
    {
      "name": "no_collision",
      "passed": true,
      "reason": null,
      "detail": "collision_count=0, partners=[]"
    }
  ],
  "metrics": {
    "time_to_goal_s": 56.417,
    "min_goal_dist_m": 0.0,
    "final_dist_m": 0.0008,
    "final_yaw_err_rad": 2.4459,
    "final_pose": [
      7.9993,
      16.4997,
      -2.8235
    ],
    "collision_count": 0,
    "collision_partners": [],
    "first_collision_t": null,
    "sim_time_s": 121.0,
    "wall_time_s": 94.0,
    "frames": 7260
  },
  "aborted_after_collision": false,
  "seed": 42,
  "_wall_s": 114.9
}
```

같은 규칙 그대로, `[EDIT REGION]` 블록을 고쳐 다시 제출하십시오.
```

**생성**: 11.4s · 출력 2116 tok (185.0 tok/s) · 추론 0 tok · 프롬프트 11286 tok · finish=stop · splice 복원

**나온 코드** (`gpu_gpt_oss_120b_a4_t5_carter_run.py`, EDIT REGION 170줄):

```python
# [EDIT REGION] mission controller - modify ONLY this block
# ===========================================================================

def _wrap_angle(angle):
    """Wrap angle into the interval [-π, π]."""
    while angle > math.pi:
        angle -= 2.0 * math.pi
    while angle < -math.pi:
        angle += 2.0 * math.pi
    return angle


def _min_dist_in_range(scan, low, high):
    """
    Return the smallest distance reported by the scan for bearings in
    [low, high].  If no beam falls in the interval, return the max range (6.0).
    """
    best = 6.0
    for bearing, dist in scan:
        if low <= bearing <= high and dist < best:
            best = dist
    return best


def controller(t, pose, env):
    """
    Way‑point based deterministic controller.

    1. Navigate around the large central box (arena_box_06) using two hard‑coded
       way‑points (left side → then above the box).
    2. While travelling, follow a proportional heading controller and add a
       repulsive angular bias derived from the 180° ray‑scan to avoid all other
       obstacles.
    3. When the robot reaches the final goal position, rotate in place until
       the yaw matches the required goal yaw before signalling ``done``.
    """
    # ----------------------------------------------------------------------
    # Tunable constants (deterministic)
    # ----------------------------------------------------------------------
    MAX_SPEED = 1.0                # m/s
... (130줄 생략)
```

**판정**: **PASS** · 최종거리 0.6966 m · 충돌 0 · 도달 56.433 s

