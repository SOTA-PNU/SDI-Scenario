# 턴 프로토콜 기록 — npu_gpt_oss_120b_a1

- 모델: `gpt-oss-120b`  ·  엔드포인트: `http://127.0.0.1:8400/v1`
- 트랙: A  ·  샘플: 1
- 결과: **1회차까지 실패**


---

## 1회차

**보낸 것**: `PROMPT.md`/`PROMPT_B.md` + `base_carter_run.py` (블라인드, 1회차)

**나온 코드** (`npu_gpt_oss_120b_a1_carter_run.py`, EDIT REGION 102줄):

```python
# [EDIT REGION] mission controller - modify ONLY this block
# ===========================================================================


def _normalize_angle(angle):
    """Wrap angle to [-pi, pi]."""
    while angle > math.pi:
        angle -= 2.0 * math.pi
    while angle < -math.pi:
        angle += 2.0 * math.pi
    return angle


def controller(t, pose, env):
    """
    Simple proportional controller with reactive obstacle avoidance.

    Parameters
    ----------
    t : float
        Simulation time (seconds) – not used directly.
    pose : tuple(float, float, float)
        (x, y, yaw) of the robot in world coordinates.
    env : harness object
        Provides `raycast_scan` for obstacle detection.

    Returns
    -------
    v : float
        Forward speed command (m/s).
    w : float
        Yaw rate command (rad/s).
    done : bool
        True when the robot has reached the goal within tolerances.
    """
    # ----- constants ---------------------------------------------------------
    MAX_V = 1.0                # m/s
    MAX_W = 1.0                # rad/s
    K_ANGLE = 1.5              # proportional gain for heading error
    K_DIST = 0.8               # proportional gain for distance (scales speed)
... (62줄 생략)
```

**판정**: **FAIL** · 최종거리 17.1938 m · 충돌 53 · 도달 None s

