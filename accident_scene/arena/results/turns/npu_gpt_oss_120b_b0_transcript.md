# 턴 프로토콜 기록 — npu_gpt_oss_120b_b0

- 모델: `gpt-oss-120b`  ·  엔드포인트: `http://127.0.0.1:8400/v1`
- 트랙: B  ·  샘플: 0
- 결과: **8회차까지 실패**


---

## 1회차

**보낸 것**: `PROMPT.md`/`PROMPT_B.md` + `base_carter_run.py` (블라인드, 1회차)

**나온 코드** (`npu_gpt_oss_120b_b0_carter_run.py`, EDIT REGION 87줄):

```python
# [EDIT REGION] mission controller - modify ONLY this block
# ===========================================================================


def controller(t, pose, env):
    """
    Simple reactive controller for Track B.

    * Uses only the forward 180° raycast sensor.
    * Drives toward the goal while keeping a safety distance from obstacles.
    * Stops when within the position and yaw tolerances defined in MISSION.
    """
    # Unpack current pose and goal
    x, y, yaw = pose
    goal_x, goal_y, goal_yaw = GOAL

    # Compute distance and angle to the goal
    dx = goal_x - x
    dy = goal_y - y
    distance_to_goal = math.hypot(dx, dy)

    # Helper to wrap angle to [-pi, pi]
    def wrap_angle(a):
        return math.atan2(math.sin(a), math.cos(a))

    # Check termination condition
    pos_tol = MISSION["position_tolerance_m"]
    yaw_tol = MISSION["yaw_tolerance_rad"]
    if distance_to_goal <= pos_tol:
        yaw_error = wrap_angle(goal_yaw - yaw)
        if abs(yaw_error) <= yaw_tol:
            # Goal reached and correctly oriented
            return 0.0, 0.0, True

    # Sensor scan
    scans = env.raycast_scan()  # returns list of (bearing, distance)

    # Parameters
    max_speed = 1.0          # m/s
    max_angular = 1.0        # rad/s
... (47줄 생략)
```

**판정**: **FAIL** · 최종거리 14.462 m · 충돌 360 · 도달 None s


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
    "final_dist_m": 14.462,
    "final_yaw_err_rad": 1.018,
    "collision_count": 360,
    "min_goal_dist_m": 14.4653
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

**생성**: 53.4s · 출력 1575 tok (29.5 tok/s) · 추론 421 tok · 프롬프트 5555 tok · finish=stop · splice 복원

**나온 코드** (`npu_gpt_oss_120b_b0_t2_carter_run.py`, EDIT REGION 130줄):

```python
# [EDIT REGION] mission controller - modify ONLY this block
# ===========================================================================

def controller(t, pose, env):
    """
    Reactive potential‑field controller for Track B.

    * Uses only the 180° ray‑cast sensor (env.raycast_scan).
    * Generates an attractive vector toward the goal and repulsive vectors
      away from obstacles that are closer than REPEL_RANGE.
    * The resulting heading is used in a simple proportional controller.
    * Forward speed is reduced when obstacles are nearby and is set to zero
      if anything is closer than STOP_DISTANCE.
    * Stops (done=True) when both position and yaw are within the tolerances
      defined in MISSION.
    """
    # ----------------------------------------------------------------------
    # unpack pose and goal
    # ----------------------------------------------------------------------
    x, y, yaw = pose
    goal_x, goal_y, goal_yaw = GOAL

    # ----------------------------------------------------------------------
    # helper to wrap angles to [-π, π]
    # ----------------------------------------------------------------------
    def wrap_angle(a):
        return math.atan2(math.sin(a), math.cos(a))

    # ----------------------------------------------------------------------
    # check for termination (goal reached & correctly oriented)
    # ----------------------------------------------------------------------
    dx = goal_x - x
    dy = goal_y - y
    dist_to_goal = math.hypot(dx, dy)

    pos_tol = MISSION["position_tolerance_m"]
    yaw_tol = MISSION["yaw_tolerance_rad"]

    if dist_to_goal <= pos_tol:
        yaw_error = wrap_angle(goal_yaw - yaw)
... (90줄 생략)
```

**판정**: **FAIL** · 최종거리 14.7678 m · 충돌 360 · 도달 None s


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
    "final_dist_m": 14.7678,
    "final_yaw_err_rad": 1.0138,
    "collision_count": 360,
    "min_goal_dist_m": 14.7677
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

**생성**: 72.7s · 출력 2076 tok (28.5 tok/s) · 추론 887 tok · 프롬프트 6982 tok · finish=stop · splice 복원

**나온 코드** (`npu_gpt_oss_120b_b0_t3_carter_run.py`, EDIT REGION 136줄):

```python
# [EDIT REGION] mission controller - modify ONLY this block
# ===========================================================================

def controller(t, pose, env):
    """
    Conservative potential‑field controller (Track B).

    * Only the 180° ray‑cast sensor is used.
    * An attractive vector points to the goal.
    * Repulsive vectors are generated for every obstacle inside a safety radius.
      The repulsion is stronger the closer the obstacle and the more it lies
      directly in front of the robot (weight by cos(bearing)).
    * Forward speed is kept low (≤ 0.5 m/s) and is reduced when anything is
      closer than the safety radius; it is forced to zero if an obstacle is
      nearer than STOP_DISTANCE.
    * The robot stops (done=True) when it is inside the position tolerance and
      its yaw error is within the yaw tolerance.
    """
    # ----------------------------------------------------------------------
    # unpack current pose and goal pose
    # ----------------------------------------------------------------------
    x, y, yaw = pose
    goal_x, goal_y, goal_yaw = GOAL

    # ----------------------------------------------------------------------
    # helper: wrap angle to [-π, π]
    # ----------------------------------------------------------------------
    def wrap_angle(a):
        return math.atan2(math.sin(a), math.cos(a))

    # ----------------------------------------------------------------------
    # termination test – position + yaw within tolerances
    # ----------------------------------------------------------------------
    dx = goal_x - x
    dy = goal_y - y
    dist_to_goal = math.hypot(dx, dy)

    pos_tol = MISSION["position_tolerance_m"]
    yaw_tol = MISSION["yaw_tolerance_rad"]
    if dist_to_goal <= pos_tol:
... (96줄 생략)
```

**판정**: **FAIL** · 최종거리 27.6944 m · 충돌 360 · 도달 None s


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
    "final_dist_m": 27.6944,
    "final_yaw_err_rad": 0.1166,
    "collision_count": 360,
    "min_goal_dist_m": 27.704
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

**생성**: 75.1s · 출력 2257 tok (30.0 tok/s) · 추론 759 tok · 프롬프트 8443 tok · finish=stop · splice 복원

**나온 코드** (`npu_gpt_oss_120b_b0_t4_carter_run.py`, EDIT REGION 169줄):

```python
# [EDIT REGION] mission controller - modify ONLY this block
# ===========================================================================

# ---- simple persistent state -------------------------------------------------
# These globals survive across controller calls.  They are **not** imports,
# they merely remember a last‑turn direction and a “stuck” counter.
_last_turn = 1          # 1 → turn left, -1 → turn right (initial guess)
_stuck_counter = 0      # counts consecutive steps with almost no motion


def controller(t, pose, env):
    """
    Conservative potential‑field controller (Track B).

    * Uses only `env.raycast_scan()` (180° forward fan, 61 beams).
    * Attractive vector points to the goal.
    * Repulsive vectors are generated from every beam that sees an obstacle
      inside `SAFE_RANGE`.  The repulsion strength grows quickly as distance
      shrinks and is weighted by `cos(bearing)` so that obstacles straight
      ahead push harder than those at the side.
    * Forward speed is kept modest (≤ 0.7 m/s) and is reduced when anything
      is nearer than `SAFE_RANGE`; it is forced to zero if an obstacle is
      closer than `STOP_DIST`.
    * If the robot appears “stuck” (very low speed and almost no heading
      error for a short while) it forces a turn in the opposite direction
      of the last turn to try to get out.
    * The mission ends (`done=True`) when the robot is inside the position
      tolerance **and** its yaw error is within the yaw tolerance.
    """
    # ----------------------------------------------------------------------
    # unpack pose and goal
    # ----------------------------------------------------------------------
    global _last_turn, _stuck_counter

    x, y, yaw = pose
    goal_x, goal_y, goal_yaw = GOAL

    # ----------------------------------------------------------------------
    # helpers
    # ----------------------------------------------------------------------
... (129줄 생략)
```

**판정**: **FAIL** · 최종거리 27.8248 m · 충돌 360 · 도달 None s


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
    "final_dist_m": 27.8248,
    "final_yaw_err_rad": 0.0473,
    "collision_count": 360,
    "min_goal_dist_m": 27.8151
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

**생성**: 61.7s · 출력 1766 tok (28.6 tok/s) · 추론 580 tok · 프롬프트 10214 tok · finish=stop · splice 복원

**나온 코드** (`npu_gpt_oss_120b_b0_t5_carter_run.py`, EDIT REGION 128줄):

```python
# [EDIT REGION] mission controller - modify ONLY this block
# ===========================================================================

# ---- simple persistent state -------------------------------------------------
# These globals survive across calls.  They are **not** imports,
# they merely remember how long we have been rotating in place and which
# direction we are currently trying.
_rotate_steps = 0          # number of consecutive steps we have been rotating
_rotate_dir   = 1          # 1 → turn left, -1 → turn right (initial guess)


def controller(t, pose, env):
    """
    Very conservative “go‑straight‑until‑blocked‑then‑turn‑left” controller.

    * Only `env.raycast_scan()` is used (180° fan, 61 beams).
    * If the forward 30° sector is clear farther than SAFE_FRONT, the robot
      drives forward at a modest speed while steering proportionally to the
      heading error toward the goal.
    * If something is closer than SAFE_FRONT, the robot stops and rotates in
      place (initially to the left).  After ROTATE_LIMIT steps without the
      front becoming clear the turn direction is flipped – this helps escape
      dead‑ends.
    * An emergency stop is performed if any beam reports a distance below
      STOP_DIST (collision‑imminent).
    * The mission ends (`done=True`) when the robot is inside the position
      tolerance **and** its yaw error is within the yaw tolerance.
    """
    # ----------------------------------------------------------------------
    # unpack pose and goal
    # ----------------------------------------------------------------------
    global _rotate_steps, _rotate_dir

    x, y, yaw = pose
    goal_x, goal_y, goal_yaw = GOAL

    # ----------------------------------------------------------------------
    # helpers
    # ----------------------------------------------------------------------
    def wrap_angle(a):
... (88줄 생략)
```

**판정**: **FAIL** · 최종거리 27.4296 m · 충돌 205 · 도달 None s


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
    "final_dist_m": 27.4296,
    "final_yaw_err_rad": 0.5231,
    "collision_count": 205,
    "min_goal_dist_m": 27.4586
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

**생성**: 58.3s · 출력 1681 tok (28.8 tok/s) · 추론 374 tok · 프롬프트 11673 tok · finish=stop · splice 복원

**나온 코드** (`npu_gpt_oss_120b_b0_t6_carter_run.py`, EDIT REGION 140줄):

```python
# [EDIT REGION] mission controller - modify ONLY this block
# ===========================================================================

# ---- persistent simple state ------------------------------------------------
# These globals survive across controller invocations.
_mode      = "go"      # "go" = drive toward goal, "turn" = rotate in place
_turn_dir  = 1         # 1 → turn left, -1 → turn right (initial guess)


def controller(t, pose, env):
    """
    Minimal bug‑style controller (Track B).

    * Only the forward 180° ray‑cast sensor (`env.raycast_scan`) is used.
    * While the sector directly ahead is clear beyond SAFE_FRONT the robot
      drives forward, steering proportionally toward the goal.
    * When an obstacle is detected within SAFE_FRONT the robot switches to
      “turn” mode and rotates in place (initially left).  It stays in turn mode
      until the forward sector becomes clear again, then resumes “go” mode.
    * If the robot has been turning for a long time without the front clearing
      the turn direction is flipped – this helps escape dead‑ends.
    * An emergency stop is performed if any beam reports a distance below
      STOP_DIST (collision‑imminent).  The harness will abort after a few
      seconds, but we keep the robot still.
    * The mission ends (`done=True`) when the robot is inside the position
      tolerance **and** its yaw error is within the yaw tolerance.
    """
    # ----------------------------------------------------------------------
    # unpack pose and goal
    # ----------------------------------------------------------------------
    global _mode, _turn_dir

    x, y, yaw = pose
    goal_x, goal_y, goal_yaw = GOAL

    # ----------------------------------------------------------------------
    # helpers
    # ----------------------------------------------------------------------
    def wrap_angle(a):
        """Wrap angle to [-π, π]."""
... (100줄 생략)
```

**판정**: **FAIL** · 최종거리 26.5702 m · 충돌 117 · 도달 None s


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
    "final_dist_m": 26.5702,
    "final_yaw_err_rad": 0.0484,
    "collision_count": 117,
    "min_goal_dist_m": 26.6523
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

**생성**: 104.7s · 출력 3190 tok (30.5 tok/s) · 추론 1391 tok · 프롬프트 13253 tok · finish=stop · splice 복원

**나온 코드** (`npu_gpt_oss_120b_b0_t7_carter_run.py`, EDIT REGION 183줄):

```python
# [EDIT REGION] mission controller - modify ONLY this block
# ===========================================================================

# ---- persistent simple state -------------------------------------------------
_state = "to_goal"      # "to_goal" or "wall" (right‑hand wall following)
_turn_steps = 0        # counts steps while turning in place (fallback)
_turn_dir = 1          # 1 = turn left, -1 = turn right (used only for fallback)


def controller(t, pose, env):
    """
    Bug‑style controller using only the forward 180° ray‑cast.

    * In “to_goal” mode the robot steers toward the goal.  If an obstacle is
      detected within SAFE_FRONT it switches to “wall” mode.
    * In “wall” mode the robot follows the right‑hand wall (keeping a desired
      distance).  When it re‑encounters the straight line from START to GOAL
      (cross‑track error < 0.5 m) and the front is clear, it switches back to
      “to_goal”.
    * An emergency stop is issued if any beam reports a distance below
      STOP_DIST.
    * The mission ends when the robot is inside the position tolerance **and**
      its yaw error is within the yaw tolerance.
    """
    # ----------------------------------------------------------------------
    # unpack pose and goal
    # ----------------------------------------------------------------------
    global _state, _turn_steps, _turn_dir

    x, y, yaw = pose
    goal_x, goal_y, goal_yaw = GOAL
    start_x, start_y, _ = START

    # ----------------------------------------------------------------------
    # helpers
    # ----------------------------------------------------------------------
    def wrap_angle(a):
        """Wrap angle to [-π, π]."""
        return math.atan2(math.sin(a), math.cos(a))

... (143줄 생략)
```

**판정**: **FAIL** · 최종거리 25.1327 m · 충돌 27 · 도달 None s


---

## 8회차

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
    "final_dist_m": 25.1327,
    "final_yaw_err_rad": 0.0225,
    "collision_count": 27,
    "min_goal_dist_m": 25.2151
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

> 컨텍스트 한도로 오래된 교환 1건을 잘랐습니다.

**생성**: 68.5s · 출력 1724 tok (25.2 tok/s) · 추론 378 tok · 프롬프트 12712 tok · finish=stop · splice 복원

**나온 코드** (`npu_gpt_oss_120b_b0_t8_carter_run.py`, EDIT REGION 143줄):

```python
# [EDIT REGION] mission controller - modify ONLY this block
# ===========================================================================

# ---- simple persistent state -------------------------------------------------
_last_pos = None          # (x, y) of the previous step
_stuck_cnt = 0           # counts steps with negligible motion


def controller(t, pose, env):
    """
    Very conservative reactive controller (Track B).

    * Uses only `env.raycast_scan()` (180° fan, 61 beams).
    * If the forward 30° sector is clear beyond SAFE_FRONT the robot drives
      forward at a low speed while steering proportionally toward the goal.
    * If something is nearer than SAFE_FRONT the robot rotates in place,
      turning away from the nearest obstacle.
    * An emergency stop is issued when any beam reports a distance below
      STOP_DIST (collision‑imminent).  The harness will abort after a few
      seconds, but we keep the robot still.
    * When the robot appears stuck (no appreciable movement for ~1 s) it
      forces a turn in the opposite direction of the previous turn.
    * The mission ends (`done=True`) when the robot is inside the position
      tolerance **and** its yaw error is within the yaw tolerance.
    """
    # ----------------------------------------------------------------------
    # unpack pose and goal
    # ----------------------------------------------------------------------
    global _last_pos, _stuck_cnt

    x, y, yaw = pose
    goal_x, goal_y, goal_yaw = GOAL

    # ----------------------------------------------------------------------
    # helpers
    # ----------------------------------------------------------------------
    def wrap_angle(a):
        """Wrap angle to [-π, π]."""
        return math.atan2(math.sin(a), math.cos(a))

... (103줄 생략)
```

**판정**: **FAIL** · 최종거리 31.9188 m · 충돌 0 · 도달 None s

