# A-4 에서 이동 로봇(Nova Carter)이 ROS 2 로 명령을 받는 방식

A-4(REPORT.md 실험 13)의 시험 주행과 채점은 모두 같은 경로로 로봇을 움직인다. 모델이 쓴 `controller(t, pose, env)` 가 돌려준 `(v, w)` 를 하네스가 ROS 2 `/cmd_vel` 토픽으로 발행하고, Isaac Sim 안의 로봇 액션 그래프가 그 토픽을 구독해 바퀴 속도로 바꾼다. 로봇의 위치(`pose`)는 ROS 가 아니라 Isaac 물리 상태에서 직접 읽는다.

```text
controller(t, pose, env) ──(v, w)──▶ 하네스(rclpy 노드) ──Twist /cmd_vel──▶ ROS2SubscribeTwist
      ▲                                                                       │ linear.x, angular.z
      │ pose = chassis_link 월드 자세(Isaac 물리)                             ▼
      └──────────────── 1/60 s 물리 스텝 ◀── 바퀴 관절 속도 ◀── DifferentialController(제한 적용)
```

## 1. 실행이 시작되는 방식

- 시험 주행과 채점 모두 `arena/carter_run_locked.sh` 를 거친다. 이 스크립트는 `flock -n -E 75 /tmp/carter_run_serial.lock` 로 한 번에 하나만 돌게 하고 `~/carter_ws/tools/bin/carter-run` 을 실행한다(같은 서버의 두 실행이 서로의 `/cmd_vel` 을 섞은 일이 있어 둔 잠금이다, REPORT.md 실험 11).
- `carter-run` 은 `ROS_DOMAIN_ID` 를 0 으로 두고(28행) 저장소의 `levels/run_isaac.sh` 를 부른다.
- `levels/run_isaac.sh` 는 시스템 ROS 를 불러오지 않고 Isaac 에 들어 있는 ROS 2 Humble 라이브러리를 쓴다. `ROS_DISTRO=humble`, `RMW_IMPLEMENTATION=rmw_fastrtps_cpp`, `ROS_DOMAIN_ID=0`(24–26행)으로 두고 `micromamba run -n isaacsim python <실행 파일>` 을 실행한다.
- 하네스(`levels/common/carter_env.py`)는 Isaac Sim 4.5.0 을 화면 없이 띄우고(114행), `isaacsim.ros2.bridge` 확장을 켠다(136행, 실패하면 종료 코드 2). 장면은 NVIDIA 예제 `carter_warehouse_navigation.usd`(33행)이고, 그 위에 상자 14개를 놓는다(`arena_harness.py`).

## 2. 하네스의 주행 루프 (`carter_env.py` 391–433행)

물리 스텝은 1/60 s 이고, 한 스텝마다 다음을 한 번씩 한다.

1. 시뮬레이션 시각 `t` 와 로봇 자세 `pose` 를 읽는다. `pose` 는 `chassis_link` 의 월드 자세를 Isaac 물리에서 직접 읽은 값이다(직전 스텝이 끝난 뒤의 상태). 오도메트리나 ROS 토픽이 아니다.
2. 목표 원(0.75 m) 진입, 시간 종료(600 s), `done`, 충돌 뒤 5 s 중단을 확인한다.
3. `controller()` 를 부른다. `env.raycast_scan()` 은 PhysX 광선을 바로 쏘는 함수이며 ROS 를 거치지 않는다.
4. 돌려받은 `v`, `w` 를 `Twist` 에 넣어 발행하고(`cmd.linear.x = v`, `cmd.angular.z = w`), `rclpy.spin_once` 를 한 번 부른 뒤 물리를 한 스텝 진행한다.

따라서 `controller()` 는 시뮬레이션 1초에 정확히 60번 불리고, 명령도 60번 발행된다. A-4 a0 채점은 5,345 프레임, 89.083 s 로 이와 맞는다.

## 3. ROS 2 발행 쪽

- 발행자는 하네스 프로세스 안의 rclpy 노드다(Isaac 브리지에 들어 있는 Humble rclpy). 이름은 `level_accident_arena_<실행 이름>` 이다(263–265행).
- 토픽 `/cmd_vel`, 메시지 `geometry_msgs/Twist`, QoS 는 rclpy 기본값에 큐 깊이 10 이다.
- 채우는 필드는 `linear.x`(전진 속도 m/s)와 `angular.z`(yaw 각속도 rad/s) 둘뿐이다.
- **하네스는 `v`, `w` 를 자르거나 제한하지 않는다.** 제한은 로봇 쪽에서만 걸린다.

## 4. 로봇 쪽 (Nova Carter 액션 그래프)

장면의 로봇 `Nova_Carter_ROS` 에는 `differential_drive` 액션 그래프가 있다. 매 물리 틱마다 다음 순서로 돈다.

`OnPlaybackTick` → `ROS2SubscribeTwist`(토픽 이름을 따로 정하지 않아 기본값 `cmd_vel`) → `BreakVector3`(linear 의 x, angular 의 z) → `DifferentialController` → `IsaacArticulationController`(관절 `joint_wheel_left`, `joint_wheel_right`)

`DifferentialController` 는 구독자의 실행 출력이 아니라 틱에 연결되어 있어, 매 틱 마지막으로 받은 명령으로 돈다. 설정값과 동작은 다음과 같다.

| 값 | 설정 |
|---|---|
| 바퀴 반지름 | 0.14 m |
| 바퀴 간격 | 0.413 m |
| 최고 전진 속도 | ±2.0 m/s 로 자름 |
| 최고 회전 속도 | ±3.0 rad/s 로 자름 |
| 가속, 감속 | 2.0 m/s², 2.0 m/s² (스텝마다 속도 변화를 제한) |
| 각가속 | 2.68 rad/s² |
| 바퀴 속도 상한 | 정하지 않음(사실상 없음) |

- 자른 뒤의 속도로 바퀴 속도를 `(2v ∓ w × 0.413) / (2 × 0.14)` rad/s 로 계산해 두 바퀴 관절의 속도 목표로 준다(`OgnDifferentialController.cpp` 92–133행).
- 바퀴 관절은 속도 구동이다(stiffness 0, damping 5.7e7, 최대 힘 제한 없음). 관절 속도 상한, 바퀴 마찰, 질량은 S3 의 하위 USD 에 있어 이 서버의 파일로는 확인하지 못했다.

## 5. 시간과 지연

- 발행에서 바퀴 반영까지의 정확한 프레임 수는 컴파일된 코드 안의 순서라 파일로는 정할 수 없다. 앞선 측정에서 정상 상태 약 2 프레임(33 ms)으로 맞췄고(`sim2d.py`, REPORT.md), 프레임당 벽시계 시간에 따라 달라진다.
- 시작 직후에는 더 늦다. 발행자가 준비 스텝 20번 뒤에 만들어지고, A-4 a0 궤적에서는 t = 0 에 보낸 첫 회전 명령이 약 0.08 s(5 프레임 안팎) 뒤에 반영됐다(궤적에서 추정한 값). 같은 코드의 실행끼리 최대 2.5 cm 차이가 나는 원인이다.
- `done=True` 를 돌려주면 그 스텝의 `(v, w)` 는 한 번 더 발행되고 루프가 끝난다. 그 뒤 1.0 s 동안 0 명령을 보내 멈춘 자세로 판정한다(436–443행). 이때도 감속 한계 2.0 m/s² 가 걸린다.
- `time_to_goal_s` 는 로봇 중심이 목표에서 0.75 m 안에 처음 든 스텝의 시각이다(1/60 s 단위, yaw 정렬과 무관). 판정에 쓰는 최종 자세는 정지 1 s 뒤의 자세다.

## 6. A-4 프롬프트가 속도에 대해 하는 말

하네스가 강제하는 것은 아니고, 프롬프트의 안내다.
- 추종 방법: 방향 오차가 0.35 rad 보다 크면 제자리 회전 `w = clamp(1.5e, ±0.8)`, 아니면 `v = min(0.6, 0.5 × dist + 0.1)`, 정렬은 `±0.6` rad/s (`PROMPT_A4.md` 70–73행).
- "위 속도와 이득보다 크게 올리면 경로에서 벗어나거나 정렬에서 흔들릴 수 있습니다"(76–77행), "시간 제한은 없습니다. 빨리 도착할 필요가 없으니 ... 천천히 주행해도 됩니다"(168행).
- 그래서 A-4 의 두 통과 코드는 0.6 m/s, 0.8 rad/s 를 넘지 않았다. 로봇 쪽 상한(2.0 m/s, 3.0 rad/s)의 30%, 27% 다.

## 7. 확인한 방법과 남은 불확실성

- 하네스, 실행 스크립트, `OgnDifferentialController.cpp` 는 이 서버의 파일을 직접 읽었다.
- 액션 그래프 값은 2026-09-11 에 받아 둔 `Nova_Carter_ROS.usd` 사본을 Isaac 의 USD 라이브러리로 읽었다. S3 원본과 바이트까지 같은지는 확인하지 않았다. 다만 앞선 주행 궤적에서 맞춘 가속(약 2.05 m/s²)과 각가속(약 2.5–2.6 rad/s²)이 설정값과 맞는다.
- 프레임 지연은 코드가 아니라 측정과 추정으로 정한 값이다.
