# A-1~A-4 에서 모델이 Isaac Sim 으로부터 받은 JSON 원문

정식 기록만 모았다(A-2 의 무효 2회차 시도 제외). 채점 피드백은 모델에게 간 메시지 속 JSON 블록 그대로(들여쓰기 2),
시험 주행은 도구 결과 메시지 그대로(한 줄 JSON)다. 출처 파일은 각 제목에 있다.

## A-1 a0 채점 피드백
`results/turns/.../npu_gpt_oss_120b_pA1_a0_t2_request.json`

```json
{
  "level": "accident_arena",
  "variant": "npu_gpt_oss_120b_pA1_a0",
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
      "detail": "final_dist=14.985m (tol 0.75), yaw_err=0.976rad (tol 0.26)"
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
    "min_goal_dist_m": 14.9852,
    "final_dist_m": 14.985,
    "final_yaw_err_rad": 0.9757,
    "final_pose": [
      1.2308,
      3.1311,
      0.0381
    ],
    "collision_count": 0,
    "collision_partners": [],
    "first_collision_t": null,
    "sim_time_s": 121.0,
    "wall_time_s": 93.7,
    "frames": 7260
  },
  "aborted_after_collision": false,
  "seed": 42,
  "_wall_s": 115.6
}
```

## A-1 a0 채점 피드백 (상한 뒤 3회차 요청에 실림, 집계 제외)
`results/turns/.../npu_gpt_oss_120b_pA1_a0_t3_request.json`

```json
{
  "level": "accident_arena",
  "variant": "npu_gpt_oss_120b_pA1_a0_t2",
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
      "detail": "final_dist=17.806m (tol 0.75), yaw_err=0.641rad (tol 0.26)"
    },
    {
      "name": "no_collision",
      "passed": false,
      "reason": "collision",
      "detail": "collision_count=360, partners=['/World/arena_box_02']"
    }
  ],
  "metrics": {
    "time_to_goal_s": null,
    "min_goal_dist_m": 18.0288,
    "final_dist_m": 17.8057,
    "final_yaw_err_rad": 0.6411,
    "final_pose": [
      -1.5016,
      1.4413,
      1.6549
    ],
    "collision_count": 360,
    "collision_partners": [
      "/World/arena_box_02"
    ],
    "first_collision_t": 25.15,
    "sim_time_s": 31.15,
    "wall_time_s": 24.1,
    "frames": 1869
  },
  "aborted_after_collision": true,
  "seed": 42,
  "_wall_s": 45.0
}
```

## A-1 a1 채점 피드백
`results/turns/.../npu_gpt_oss_120b_pA1_a1_t2_request.json`

```json
{
  "level": "accident_arena",
  "variant": "npu_gpt_oss_120b_pA1_a1",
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
      "detail": "final_dist=27.089m (tol 0.75), yaw_err=1.911rad (tol 0.26)"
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
    "min_goal_dist_m": 26.5807,
    "final_dist_m": 27.0887,
    "final_yaw_err_rad": 1.9109,
    "final_pose": [
      -9.6487,
      -4.0506,
      2.9247
    ],
    "collision_count": 0,
    "collision_partners": [],
    "first_collision_t": null,
    "sim_time_s": 121.0,
    "wall_time_s": 111.6,
    "frames": 7260
  },
  "aborted_after_collision": false,
  "seed": 42,
  "_wall_s": 132.7
}
```

## A-1 a2 채점 피드백
`results/turns/.../npu_gpt_oss_120b_pA1_a2_t2_request.json`

```json
{
  "level": "accident_arena",
  "variant": "npu_gpt_oss_120b_pA1_a2",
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
      "detail": "final_dist=28.655m (tol 0.75), yaw_err=1.723rad (tol 0.26)"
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
    "min_goal_dist_m": 28.6538,
    "final_dist_m": 28.6549,
    "final_yaw_err_rad": 1.7233,
    "final_pose": [
      -7.1805,
      -7.8035,
      2.7371
    ],
    "collision_count": 0,
    "collision_partners": [],
    "first_collision_t": null,
    "sim_time_s": 121.0,
    "wall_time_s": 93.0,
    "frames": 7260
  },
  "aborted_after_collision": false,
  "seed": 42,
  "_wall_s": 114.0
}
```

## A-1 a3 채점 피드백
`results/turns/.../npu_gpt_oss_120b_pA1_a3_t2_request.json`

```json
{
  "level": "accident_arena",
  "variant": "npu_gpt_oss_120b_pA1_a3",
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
      "detail": "final_dist=22.779m (tol 0.75), yaw_err=0.025rad (tol 0.26)"
    },
    {
      "name": "no_collision",
      "passed": false,
      "reason": "collision",
      "detail": "collision_count=20, partners=['/World/arena_box_00']"
    }
  ],
  "metrics": {
    "time_to_goal_s": null,
    "min_goal_dist_m": 23.0571,
    "final_dist_m": 22.7791,
    "final_yaw_err_rad": 0.025,
    "final_pose": [
      -3.5483,
      -3.1348,
      1.0388
    ],
    "collision_count": 20,
    "collision_partners": [
      "/World/arena_box_00"
    ],
    "first_collision_t": 5.85,
    "sim_time_s": 11.85,
    "wall_time_s": 9.2,
    "frames": 711
  },
  "aborted_after_collision": true,
  "seed": 42,
  "_wall_s": 30.5
}
```

## A-1 a3 채점 피드백 (상한 뒤 3회차 요청에 실림, 집계 제외)
`results/turns/.../npu_gpt_oss_120b_pA1_a3_t3_request.json`

```json
{
  "level": "accident_arena",
  "variant": "npu_gpt_oss_120b_pA1_a3_t2",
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
      "detail": "final_dist=27.407m (tol 0.75), yaw_err=2.076rad (tol 0.26)"
    },
    {
      "name": "no_collision",
      "passed": false,
      "reason": "collision",
      "detail": "collision_count=360, partners=['/World/arena_box_13']"
    }
  ],
  "metrics": {
    "time_to_goal_s": null,
    "min_goal_dist_m": 27.4073,
    "final_dist_m": 27.4069,
    "final_yaw_err_rad": 2.0756,
    "final_pose": [
      0.9293,
      -9.9791,
      3.0894
    ],
    "collision_count": 360,
    "collision_partners": [
      "/World/arena_box_13"
    ],
    "first_collision_t": 17.533,
    "sim_time_s": 23.533,
    "wall_time_s": 17.6,
    "frames": 1412
  },
  "aborted_after_collision": true,
  "seed": 42,
  "_wall_s": 38.5
}
```

## A-1 a4 채점 피드백
`results/turns/.../npu_gpt_oss_120b_pA1_a4_t2_request.json`

```json
{
  "level": "accident_arena",
  "variant": "npu_gpt_oss_120b_pA1_a4",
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
      "detail": "final_dist=27.144m (tol 0.75), yaw_err=0.101rad (tol 0.26)"
    },
    {
      "name": "no_collision",
      "passed": false,
      "reason": "collision",
      "detail": "collision_count=360, partners=['/World/arena_box_00']"
    }
  ],
  "metrics": {
    "time_to_goal_s": null,
    "min_goal_dist_m": 27.188,
    "final_dist_m": 27.1435,
    "final_yaw_err_rad": 0.1006,
    "final_pose": [
      -5.9954,
      -6.7572,
      0.9132
    ],
    "collision_count": 360,
    "collision_partners": [
      "/World/arena_box_00"
    ],
    "first_collision_t": 5.5,
    "sim_time_s": 11.5,
    "wall_time_s": 8.7,
    "frames": 690
  },
  "aborted_after_collision": true,
  "seed": 42,
  "_wall_s": 30.1
}
```

## A-1 a4 채점 피드백 (상한 뒤 3회차 요청에 실림, 집계 제외)
`results/turns/.../npu_gpt_oss_120b_pA1_a4_t3_request.json`

```json
{
  "level": "accident_arena",
  "variant": "npu_gpt_oss_120b_pA1_a4_t2",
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
      "detail": "final_dist=15.401m (tol 0.75), yaw_err=1.758rad (tol 0.26)"
    },
    {
      "name": "no_collision",
      "passed": false,
      "reason": "collision",
      "detail": "collision_count=360, partners=['/World/arena_box_03']"
    }
  ],
  "metrics": {
    "time_to_goal_s": null,
    "min_goal_dist_m": 15.124,
    "final_dist_m": 15.401,
    "final_yaw_err_rad": 1.758,
    "final_pose": [
      -0.311,
      3.534,
      2.7718
    ],
    "collision_count": 360,
    "collision_partners": [
      "/World/arena_box_03"
    ],
    "first_collision_t": 47.7,
    "sim_time_s": 53.7,
    "wall_time_s": 46.5,
    "frames": 3222
  },
  "aborted_after_collision": true,
  "seed": 42,
  "_wall_s": 68.0
}
```

## A-2 a0 채점 피드백
`results/turns/.../npu_gpt_oss_120b_pA2_a0_c09_request.json`

```json
{
  "level": "accident_arena",
  "variant": "npu_gpt_oss_120b_pA2_a0",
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
    "timeout_s": 600.0,
    "no_collision": true
  },
  "oracles": [
    {
      "name": "reached_goal",
      "passed": false,
      "reason": "not_at_goal",
      "detail": "final_dist=22.579m (tol 0.75), yaw_err=0.130rad (tol 0.26)"
    },
    {
      "name": "no_collision",
      "passed": false,
      "reason": "collision",
      "detail": "collision_count=160, partners=['/World/warehouse_with_forklifts/Forklift_01/S_ForkliftBody']"
    }
  ],
  "metrics": {
    "time_to_goal_s": null,
    "min_goal_dist_m": 22.7481,
    "final_dist_m": 22.5793,
    "final_yaw_err_rad": 0.1297,
    "final_pose": [
      -4.9693,
      -1.983,
      0.8841
    ],
    "collision_count": 160,
    "collision_partners": [
      "/World/warehouse_with_forklifts/Forklift_01/S_ForkliftBody"
    ],
    "first_collision_t": 47.5,
    "sim_time_s": 53.5,
    "wall_time_s": 50.7,
    "frames": 3210
  },
  "aborted_after_collision": true,
  "seed": 42
}
```

## A-2 a1 채점 피드백
`results/turns/.../npu_gpt_oss_120b_pA2_a1_c05_request.json`

```json
{
  "level": "accident_arena",
  "variant": "npu_gpt_oss_120b_pA2_a1",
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
    "timeout_s": 600.0,
    "no_collision": true
  },
  "oracles": [
    {
      "name": "reached_goal",
      "passed": false,
      "reason": "not_at_goal",
      "detail": "final_dist=17.415m (tol 0.75), yaw_err=1.005rad (tol 0.26)"
    },
    {
      "name": "no_collision",
      "passed": false,
      "reason": "collision",
      "detail": "collision_count=72, partners=['/World/arena_box_02']"
    }
  ],
  "metrics": {
    "time_to_goal_s": null,
    "min_goal_dist_m": 17.467,
    "final_dist_m": 17.4147,
    "final_yaw_err_rad": 1.0054,
    "final_pose": [
      -1.5513,
      1.9383,
      0.0084
    ],
    "collision_count": 72,
    "collision_partners": [
      "/World/arena_box_02"
    ],
    "first_collision_t": 42.1,
    "sim_time_s": 48.1,
    "wall_time_s": 41.4,
    "frames": 2886
  },
  "aborted_after_collision": true,
  "seed": 42
}
```

## A-2 a0 시험 주행
`results/turns/.../npu_gpt_oss_120b_pA2_a0_c01_tool1.json`

```json
{"test": 1, "tests_left": 9, "static_check": "ok", "sim_seconds": 600.0, "result": {"level": "accident_arena", "variant": "npu_gpt_oss_120b_pA2_a0_t1_test01", "verdict": "fail", "goal": {"x": 8.0, "y": 16.5, "yaw": 1.0138}, "criteria": {"position_tolerance_m": 0.75, "yaw_tolerance_rad": 0.26, "max_time_to_goal_s": null, "timeout_s": 600.0, "no_collision": true}, "oracles": [{"name": "reached_goal", "passed": false, "reason": "not_at_goal", "detail": "final_dist=27.961m (tol 0.75), yaw_err=0.991rad (tol 0.26)"}, {"name": "no_collision", "passed": false, "reason": "collision", "detail": "collision_count=360, partners=['/World/arena_box_00']"}], "metrics": {"time_to_goal_s": null, "min_goal_dist_m": 27.9584, "final_dist_m": 27.9613, "final_yaw_err_rad": 0.9908, "final_pose": [-7.6047, -6.7019, 0.023], "collision_count": 360, "collision_partners": ["/World/arena_box_00"], "first_collision_t": 7.167, "sim_time_s": 13.167, "wall_time_s": 10.0, "frames": 790}, "aborted_after_collision": true, "seed": 42, "_wall_s": 31.2}, "trajectory": [[0.0, -9.0, -10.8, 1.014], [0.17, -8.995, -10.793, 1.023], [0.33, -8.968, -10.742, 1.096], [0.5, -8.925, -10.64, 1.234], [0.67, -8.889, -10.511, 1.352], [0.83, -8.867, -10.38, 1.438], [1.0, -8.854, -10.248, 1.499], [1.17, -8.848, -10.114, 1.544], [1.33, -8.846, -9.981, 1.577], [1.5, -8.849, -9.848, 1.6], [1.67, -8.854, -9.714, 1.618], [1.83, -8.862, -9.581, 1.631], [2.0, -8.87, -9.447, 1.64], [2.17, -8.88, -9.314, 1.647], [2.33, -8.89, -9.186, 1.652], [2.5, -8.9, -9.07, 1.656], [2.67, -8.909, -8.965, 1.659], [2.83, -8.918, -8.871, 1.661], [3.0, -8.925, -8.786, 1.663], [3.17, -8.933, -8.709, 1.664], [3.33, -8.939, -8.639, 1.665], [3.5, -8.945, -8.577, 1.665], [3.67, -8.95, -8.52, 1.665], [3.83, -8.955, -8.471, 1.664], [4.0, -8.956, -8.458, 1.612], [4.17, -8.956, -8.458, 1.489], [4.33, -8.953, -8.441, 1.324], [4.5, -8.928, -8.373, 1.156], [4.67, -8.869, -8.265, 1.013], [4.83, -8.792, -8.156, 0.912], [5.0, -8.706, -8.054, 0.841], [5.17, -8.614, -7.957, 0.791], [5.33, -8.518, -7.864, 0.756], [5.5, -8.42, -7.774, 0.731], [5.67, -8.32, -7.686, 0.714], [5.83, -8.226, -7.605, 0.703], [6.0, -8.141, -7.535, 0.694], [6.17, -8.068, -7.474, 0.689], [6.33, -8.003, -7.421, 0.684], [6.5, -7.946, -7.374, 0.682], [6.67, -7.894, -7.332, 0.68], [6.83, -7.842, -7.29, 0.678], [7.0, -7.79, -7.248, 0.677], [7.17, -7.737, -7.206, 0.677], [7.33, -7.704, -7.169, 0.664], [7.5, -7.702, -7.146, 0.645], [7.67, -7.703, -7.123, 0.657], [7.83, -7.705, -7.102, 0.67], [8.0, -7.706, -7.081, 0.682], [8.17, -7.707, -7.059, 0.691], [8.33, -7.708, -7.037, 0.698], [8.5, -7.708, -7.015, 0.702], [8.67, -7.708, -6.993, 0.706], [8.83, -7.709, -6.97, 0.708], [9.0, -7.709, -6.947, 0.707], [9.17, -7.708, -6.924, 0.702], [9.33, -7.707, -6.9, 0.693], [9.5, -7.706, -6.875, 0.677], [9.67, -7.703, -6.849, 0.651], [9.83, -7.699, -6.821, 0.617], [10.0, -7.695, -6.793, 0.572], [10.17, -7.686, -6.766, 0.499], [10.33, -7.673, -6.743, 0.401], [10.5, -7.657, -6.731, 0.296], [10.67, -7.641, -6.723, 0.203], [10.83, -7.625, -6.719, 0.119], [11.0, -7.61, -6.713, 0.05], [11.17, -7.6, -6.704, 0.002], [11.33, -7.6, -6.702, -0.0], [11.5, -7.6, -6.702, -0.0], [11.67, -7.6, -6.702, 0.0], [11.83, -7.6, -6.702, 0.0], [12.0, -7.6, -6.702, -0.0], [12.17, -7.6, -6.702, -0.0]], "harness_events": ["[mission] aborting 5.0s after first collision (t=12.17s, collisions=300)"], "controller_output": [], "wall_s": 91.8}
```

## A-2 a0 시험 주행
`results/turns/.../npu_gpt_oss_120b_pA2_a0_c09_tool1.json`

```json
{"test": 1, "tests_left": 9, "static_check": "ok", "sim_seconds": 600.0, "result": {"level": "accident_arena", "variant": "npu_gpt_oss_120b_pA2_a0_t2_test01", "verdict": "fail", "goal": {"x": 8.0, "y": 16.5, "yaw": 1.0138}, "criteria": {"position_tolerance_m": 0.75, "yaw_tolerance_rad": 0.26, "max_time_to_goal_s": null, "timeout_s": 600.0, "no_collision": true}, "oracles": [{"name": "reached_goal", "passed": false, "reason": "timeout", "detail": "final_dist=25.667m (tol 0.75), yaw_err=1.284rad (tol 0.26)"}, {"name": "no_collision", "passed": true, "reason": null, "detail": "collision_count=0, partners=[]"}], "metrics": {"time_to_goal_s": null, "min_goal_dist_m": 25.6666, "final_dist_m": 25.6666, "final_yaw_err_rad": 1.2835, "final_pose": [-7.4114, -4.0247, -0.2697], "collision_count": 0, "collision_partners": [], "first_collision_t": null, "sim_time_s": 601.0, "wall_time_s": 522.4, "frames": 36060}, "aborted_after_collision": false, "seed": 42, "_wall_s": 543.8}, "trajectory": [[0.0, -9.0, -10.8, 1.014], [7.8, -8.059, -5.449, 1.308], [15.6, -7.544, -4.013, -0.255], [23.4, -7.541, -4.013, 0.003], [31.2, -7.54, -4.013, -0.327], [39.0, -7.538, -4.013, -0.406], [46.8, -7.536, -4.013, -0.035], [54.6, -7.535, -4.014, -0.093], [62.4, -7.533, -4.014, -0.416], [70.2, -7.531, -4.015, -0.226], [78.0, -7.53, -4.015, 0.025], [85.8, -7.528, -4.015, -0.293], [93.6, -7.527, -4.016, -0.377], [101.4, -7.525, -4.016, -0.022], [109.2, -7.523, -4.016, -0.059], [117.0, -7.521, -4.017, -0.398], [124.8, -7.519, -4.018, -0.221], [132.6, -7.518, -4.018, 0.048], [140.4, -7.516, -4.018, -0.228], [148.2, -7.515, -4.018, -0.375], [156.0, -7.513, -4.019, -0.01], [163.8, -7.511, -4.019, -0.005], [171.6, -7.51, -4.019, -0.342], [179.4, -7.508, -4.02, -0.243], [187.2, -7.506, -4.02, 0.064], [195.0, -7.504, -4.02, -0.127], [202.8, -7.503, -4.021, -0.357], [210.6, -7.501, -4.021, -0.077], [218.4, -7.5, -4.021, 0.066], [226.2, -7.497, -4.021, -0.261], [234.0, -7.496, -4.021, -0.3], [241.8, -7.494, -4.022, 0.046], [249.6, -7.492, -4.022, -0.007], [257.4, -7.491, -4.022, -0.327], [265.2, -7.489, -4.022, -0.169], [273.0, -7.487, -4.022, 0.098], [280.8, -7.485, -4.022, -0.146], [288.6, -7.484, -4.023, -0.322], [296.4, -7.482, -4.023, -0.033], [304.2, -7.48, -4.023, 0.09], [312.0, -7.478, -4.023, -0.243], [319.8, -7.477, -4.023, -0.263], [327.6, -7.475, -4.023, 0.067], [335.4, -7.473, -4.023, 0.054], [343.2, -7.471, -4.023, -0.293], [351.0, -7.469, -4.024, -0.214], [358.8, -7.468, -4.024, 0.115], [366.6, -7.465, -4.023, -0.038], [374.4, -7.464, -4.024, -0.316], [382.2, -7.462, -4.024, -0.116], [390.0, -7.46, -4.024, 0.12], [397.8, -7.458, -4.024, -0.155], [405.6, -7.457, -4.024, -0.293], [413.4, -7.455, -4.024, 0.039], [421.2, -7.453, -4.024, 0.084], [429.0, -7.451, -4.024, -0.248], [436.8, -7.45, -4.024, -0.266], [444.6, -7.448, -4.024, 0.089], [452.4, -7.446, -4.024, 0.049], [460.2, -7.444, -4.024, -0.271], [468.0, -7.442, -4.024, -0.217], [475.8, -7.441, -4.024, 0.115], [483.6, -7.439, -4.024, -0.018], [491.4, -7.437, -4.024, -0.294], [499.2, -7.435, -4.024, -0.094], [507.0, -7.434, -4.024, 0.142], [514.8, -7.431, -4.024, -0.07], [522.6, -7.43, -4.024, -0.301], [530.4, -7.428, -4.024, -0.052], [538.2, -7.426, -4.024, 0.134], [546.0, -7.424, -4.024, -0.155], [553.8, -7.423, -4.024, -0.282], [561.6, -7.421, -4.024, 0.017], [569.4, -7.419, -4.024, 0.12], [577.2, -7.417, -4.024, -0.2], [585.0, -7.416, -4.024, -0.273], [592.8, -7.413, -4.024, 0.053], [600.0, -7.412, -4.024, -0.287]], "harness_events": ["[mission] TIMEOUT at t=600.00s"], "controller_output": [], "wall_s": 543.8}
```

## A-2 a0 시험 주행
`results/turns/.../npu_gpt_oss_120b_pA2_a0_c10_tool1.json`

```json
{"test": 2, "tests_left": 8, "static_check": "ok", "sim_seconds": 600.0, "runtime_error": "Traceback (most recent call last):\n  File \"~/SDI-Scenario/accident_scene/arena/npu_gpt_oss_120b_pA2_a0_t2_test02_carter_run.py\", line 171, in <module>\n    result = h.run_mission(ctrl, abort_after_collision_s=5.0)\n  File \"~/SDI-Scenario/levels/common/carter_env.py\", line 419, in run_mission\n    v, w, done = controller(t, (x, y, yaw), self)\n  File \"~/SDI-Scenario/accident_scene/arena/npu_gpt_oss_120b_pA2_a0_t2_test02_carter_run.py\", line 99, in controller\n    if _current_wp_idx >= len(_WAYPOINTS):\nNameError: name '_current_wp_idx' is not defined\n2026-10-13 03:56:08 [18,553ms] [Fatal] [omni.usd] attempted member lookup on NULL TfRefPtr<omni::graph::core::OmniGraphUsdNoticeListener>\nFatal Python error: Aborted\n\nCurrent thread 0x00007d517c368740 (most recent call first):\n  File \"~/carter_ws/mamba/envs/isaacsim/lib/python3.10/site-packages/isaacsim/extscache/omni.syntheticdata-0.6.10+d02c707b.lx64.r.cp310/omni/syntheticdata/scripts/SyntheticData.py\", line 1281 \n  File \"~/carter_ws/mamba/envs/isaacsim/lib/python3.10/site-packages/isaacsim/extscache/omni.replicator.core-1.11.35+106.5.0.lx64.r.cp310/omni/replicator/core/scripts/utils/viewport_manager.py\n  File \"~/carter_ws/mamba/envs/isaacsim/lib/python3.10/site-packages/isaacsim/exts/isaacsim.core.nodes/isaacsim/core/nodes/ogn/python/nodes/OgnIsaacCreateRenderProduct.py\", line 98 in release_\n  File \"~/carter_ws/mamba/envs/isaacsim/lib/python3.10/site-packages/isaacsim/exts/isaacsim.core.nodes/isaacsim/core/nodes/ogn/OgnIsaacCreateRenderProductDatabase.py\", line 294 in release_inst\n\nExtension modules: omni.mdl.pymdlsdk._pymdlsdk, psutil._psutil_linux, psutil._psutil_posix, numpy.core._multiarray_umath, numpy.core._multiarray_tests, numpy.linalg._umath_linalg, numpy.fft._pocketfft\ncarter-run: no result JSON at ~/SDI-Scenario/accident_scene/arena/results/npu_gpt_oss_120b_pA2_a0_t2_test02_result.json — the run did not complete.", "harness_events": [], "controller_output": [], "wall_s": 49.5}
```

## A-2 a1 시험 주행
`results/turns/.../npu_gpt_oss_120b_pA2_a1_c01_tool1.json`

```json
{"test": 1, "tests_left": 9, "static_check": "ok", "sim_seconds": 300.0, "result": {"level": "accident_arena", "variant": "npu_gpt_oss_120b_pA2_a1_t1_test01", "verdict": "fail", "goal": {"x": 8.0, "y": 16.5, "yaw": 1.0138}, "criteria": {"position_tolerance_m": 0.75, "yaw_tolerance_rad": 0.26, "max_time_to_goal_s": null, "timeout_s": 300.0, "no_collision": true}, "oracles": [{"name": "reached_goal", "passed": false, "reason": "not_at_goal", "detail": "final_dist=22.432m (tol 0.75), yaw_err=0.513rad (tol 0.26)"}, {"name": "no_collision", "passed": false, "reason": "collision", "detail": "collision_count=360, partners=['/World/arena_box_01']"}], "metrics": {"time_to_goal_s": null, "min_goal_dist_m": 22.4322, "final_dist_m": 22.4322, "final_yaw_err_rad": 0.5131, "final_pose": [-2.7272, -3.201, 1.5269], "collision_count": 360, "collision_partners": ["/World/arena_box_01"], "first_collision_t": 26.133, "sim_time_s": 32.133, "wall_time_s": 24.7, "frames": 1928}, "aborted_after_collision": true, "seed": 42, "_wall_s": 48.3}, "trajectory": [[0.0, -9.0, -10.8, 1.014], [0.4, -8.947, -10.699, 1.159], [0.8, -8.886, -10.468, 1.416], [1.2, -8.864, -10.229, 1.524], [1.6, -8.859, -9.989, 1.57], [2.0, -8.862, -9.748, 1.589], [2.4, -8.867, -9.508, 1.597], [2.8, -8.874, -9.268, 1.6], [3.2, -8.881, -9.028, 1.6], [3.6, -8.888, -8.787, 1.6], [4.0, -8.895, -8.547, 1.6], [4.4, -8.902, -8.307, 1.6], [4.8, -8.909, -8.066, 1.6], [5.2, -8.916, -7.826, 1.6], [5.6, -8.923, -7.586, 1.6], [6.0, -8.93, -7.346, 1.6], [6.4, -8.938, -7.105, 1.6], [6.8, -8.944, -6.865, 1.6], [7.2, -8.952, -6.624, 1.6], [7.6, -8.959, -6.384, 1.6], [8.0, -8.966, -6.144, 1.601], [8.4, -8.973, -5.903, 1.601], [8.8, -8.98, -5.665, 1.601], [9.2, -8.986, -5.477, 1.601], [9.6, -8.99, -5.342, 1.601], [10.0, -8.992, -5.212, 1.556], [10.4, -8.947, -4.978, 1.154], [10.8, -8.791, -4.804, 0.546], [11.2, -8.566, -4.726, 0.189], [11.6, -8.327, -4.702, 0.041], [12.0, -8.087, -4.701, -0.021], [12.4, -7.847, -4.709, -0.046], [12.8, -7.606, -4.722, -0.057], [13.2, -7.366, -4.736, -0.06], [13.6, -7.126, -4.751, -0.061], [14.0, -6.886, -4.765, -0.061], [14.4, -6.646, -4.78, -0.06], [14.8, -6.406, -4.794, -0.06], [15.2, -6.166, -4.809, -0.06], [15.6, -5.926, -4.823, -0.06], [16.0, -5.686, -4.838, -0.06], [16.4, -5.446, -4.852, -0.06], [16.8, -5.206, -4.867, -0.06], [17.2, -4.966, -4.881, -0.06], [17.6, -4.726, -4.896, -0.06], [18.0, -4.486, -4.91, -0.06], [18.4, -4.246, -4.925, -0.06], [18.8, -4.006, -4.939, -0.06], [19.2, -3.766, -4.954, -0.06], [19.6, -3.55, -4.967, -0.06], [20.0, -3.394, -4.976, -0.06], [20.4, -3.283, -4.983, -0.06], [20.8, -3.073, -4.976, 0.166], [21.2, -2.861, -4.874, 0.741], [21.6, -2.741, -4.671, 1.25], [22.0, -2.695, -4.436, 1.47], [22.4, -2.684, -4.196, 1.562], [22.8, -2.687, -3.98, 1.599], [23.2, -2.69, -3.898, 1.613], [23.6, -2.693, -3.818, 1.62], [24.0, -2.698, -3.737, 1.623], [24.4, -2.702, -3.657, 1.625], [24.8, -2.706, -3.577, 1.625], [25.2, -2.711, -3.497, 1.625], [25.6, -2.715, -3.416, 1.624], [26.0, -2.719, -3.336, 1.623], [26.4, -2.723, -3.256, 1.623], [26.8, -2.727, -3.205, 1.547], [27.2, -2.727, -3.201, 1.527], [27.6, -2.727, -3.201, 1.527], [28.0, -2.727, -3.201, 1.527], [28.4, -2.727, -3.201, 1.527], [28.8, -2.727, -3.201, 1.527], [29.2, -2.727, -3.201, 1.527], [29.6, -2.727, -3.201, 1.527], [30.0, -2.727, -3.201, 1.527], [30.4, -2.727, -3.201, 1.527], [30.8, -2.727, -3.201, 1.527], [31.13, -2.727, -3.201, 1.527]], "harness_events": ["[mission] aborting 5.0s after first collision (t=31.13s, collisions=300)"], "controller_output": [], "wall_s": 139.3}
```

## A-2 a1 시험 주행
`results/turns/.../npu_gpt_oss_120b_pA2_a1_c05_tool1.json`

```json
{"test": 1, "tests_left": 9, "static_check": "ok", "sim_seconds": 300.0, "result": {"level": "accident_arena", "variant": "npu_gpt_oss_120b_pA2_a1_t2_test01", "verdict": "fail", "goal": {"x": 8.0, "y": 16.5, "yaw": 1.0138}, "criteria": {"position_tolerance_m": 0.75, "yaw_tolerance_rad": 0.26, "max_time_to_goal_s": null, "timeout_s": 300.0, "no_collision": true}, "oracles": [{"name": "reached_goal", "passed": false, "reason": "timeout", "detail": "final_dist=31.844m (tol 0.75), yaw_err=0.004rad (tol 0.26)"}, {"name": "no_collision", "passed": true, "reason": null, "detail": "collision_count=0, partners=[]"}], "metrics": {"time_to_goal_s": null, "min_goal_dist_m": 31.8447, "final_dist_m": 31.8436, "final_yaw_err_rad": 0.0037, "final_pose": [-8.8321, -10.5314, 1.0101], "collision_count": 0, "collision_partners": [], "first_collision_t": null, "sim_time_s": 301.0, "wall_time_s": 225.9, "frames": 18060}, "aborted_after_collision": false, "seed": 42, "_wall_s": 247.2}, "trajectory": [[0.0, -9.0, -10.8, 1.014], [3.9, -8.998, -10.796, 1.014], [7.8, -8.995, -10.793, 1.014], [11.7, -8.993, -10.789, 1.014], [15.6, -8.991, -10.786, 1.014], [19.5, -8.989, -10.782, 1.014], [23.4, -8.987, -10.779, 1.014], [27.3, -8.985, -10.775, 1.014], [31.2, -8.982, -10.772, 1.014], [35.1, -8.98, -10.768, 1.014], [39.0, -8.978, -10.765, 1.014], [42.9, -8.976, -10.761, 1.014], [46.8, -8.974, -10.758, 1.014], [50.7, -8.972, -10.754, 1.014], [54.6, -8.969, -10.751, 1.014], [58.5, -8.967, -10.747, 1.014], [62.4, -8.965, -10.744, 1.014], [66.3, -8.963, -10.74, 1.014], [70.2, -8.961, -10.737, 1.014], [74.1, -8.958, -10.733, 1.014], [78.0, -8.956, -10.73, 1.013], [81.9, -8.954, -10.726, 1.013], [85.8, -8.952, -10.723, 1.013], [89.7, -8.95, -10.719, 1.013], [93.6, -8.948, -10.716, 1.013], [97.5, -8.945, -10.713, 1.013], [101.4, -8.943, -10.709, 1.013], [105.3, -8.941, -10.706, 1.013], [109.2, -8.939, -10.702, 1.013], [113.1, -8.937, -10.699, 1.013], [117.0, -8.935, -10.695, 1.013], [120.9, -8.932, -10.692, 1.013], [124.8, -8.93, -10.688, 1.013], [128.7, -8.928, -10.685, 1.013], [132.6, -8.926, -10.681, 1.013], [136.5, -8.924, -10.678, 1.013], [140.4, -8.922, -10.674, 1.013], [144.3, -8.919, -10.671, 1.013], [148.2, -8.917, -10.667, 1.013], [152.1, -8.915, -10.664, 1.013], [156.0, -8.913, -10.66, 1.013], [159.9, -8.911, -10.657, 1.013], [163.8, -8.909, -10.653, 1.013], [167.7, -8.906, -10.65, 1.013], [171.6, -8.904, -10.646, 1.012], [175.5, -8.902, -10.643, 1.012], [179.4, -8.9, -10.64, 1.012], [183.3, -8.898, -10.636, 1.012], [187.2, -8.896, -10.633, 1.012], [191.1, -8.893, -10.629, 1.012], [195.0, -8.891, -10.626, 1.012], [198.9, -8.889, -10.622, 1.012], [202.8, -8.887, -10.619, 1.012], [206.7, -8.885, -10.615, 1.012], [210.6, -8.883, -10.612, 1.012], [214.5, -8.88, -10.608, 1.012], [218.4, -8.878, -10.605, 1.012], [222.3, -8.876, -10.601, 1.012], [226.2, -8.874, -10.598, 1.012], [230.1, -8.872, -10.595, 1.012], [234.0, -8.87, -10.591, 1.012], [237.9, -8.867, -10.588, 1.012], [241.8, -8.865, -10.584, 1.011], [245.7, -8.863, -10.581, 1.011], [249.6, -8.861, -10.577, 1.011], [253.5, -8.859, -10.574, 1.011], [257.4, -8.856, -10.57, 1.011], [261.3, -8.854, -10.567, 1.011], [265.2, -8.852, -10.563, 1.011], [269.1, -8.85, -10.56, 1.011], [273.0, -8.848, -10.556, 1.011], [276.9, -8.845, -10.553, 1.011], [280.8, -8.843, -10.549, 1.01], [284.7, -8.841, -10.546, 1.01], [288.6, -8.839, -10.542, 1.01], [292.5, -8.837, -10.539, 1.01], [296.4, -8.835, -10.536, 1.01], [300.0, -8.833, -10.532, 1.01]], "harness_events": ["[mission] TIMEOUT at t=300.00s"], "controller_output": [], "wall_s": 907.3}
```

## A-2 a1 시험 주행
`results/turns/.../npu_gpt_oss_120b_pA2_a1_c06_tool1.json`

```json
{"test": 2, "tests_left": 8, "static_check": "ok", "sim_seconds": 600.0, "result": {"level": "accident_arena", "variant": "npu_gpt_oss_120b_pA2_a1_t2_test02", "verdict": "fail", "goal": {"x": 8.0, "y": 16.5, "yaw": 1.0138}, "criteria": {"position_tolerance_m": 0.75, "yaw_tolerance_rad": 0.26, "max_time_to_goal_s": null, "timeout_s": 600.0, "no_collision": true}, "oracles": [{"name": "reached_goal", "passed": false, "reason": "not_at_goal", "detail": "final_dist=27.358m (tol 0.75), yaw_err=1.787rad (tol 0.26)"}, {"name": "no_collision", "passed": false, "reason": "collision", "detail": "collision_count=360, partners=['/World/arena_box_00']"}], "metrics": {"time_to_goal_s": null, "min_goal_dist_m": 27.3591, "final_dist_m": 27.3584, "final_yaw_err_rad": 1.7869, "final_pose": [-7.426, -6.0947, -0.7731], "collision_count": 360, "collision_partners": ["/World/arena_box_00"], "first_collision_t": 12.783, "sim_time_s": 18.783, "wall_time_s": 14.1, "frames": 1127}, "aborted_after_collision": true, "seed": 42, "_wall_s": 35.8}, "trajectory": [[0.0, -9.0, -10.8, 1.014], [0.23, -8.987, -10.779, 1.043], [0.47, -8.946, -10.694, 1.188], [0.7, -8.914, -10.593, 1.309], [0.93, -8.889, -10.482, 1.381], [1.17, -8.869, -10.364, 1.425], [1.4, -8.853, -10.244, 1.452], [1.63, -8.84, -10.122, 1.468], [1.87, -8.828, -9.999, 1.477], [2.1, -8.817, -9.876, 1.483], [2.33, -8.806, -9.752, 1.486], [2.57, -8.796, -9.629, 1.488], [2.8, -8.786, -9.507, 1.489], [3.03, -8.776, -9.384, 1.49], [3.27, -8.766, -9.262, 1.49], [3.5, -8.756, -9.141, 1.49], [3.73, -8.746, -9.021, 1.489], [3.97, -8.736, -8.901, 1.489], [4.2, -8.727, -8.782, 1.489], [4.43, -8.717, -8.664, 1.489], [4.67, -8.707, -8.546, 1.489], [4.9, -8.698, -8.43, 1.489], [5.13, -8.688, -8.314, 1.489], [5.37, -8.679, -8.199, 1.489], [5.6, -8.67, -8.085, 1.489], [5.83, -8.661, -7.973, 1.489], [6.07, -8.652, -7.862, 1.489], [6.3, -8.643, -7.752, 1.489], [6.53, -8.634, -7.643, 1.489], [6.77, -8.625, -7.537, 1.489], [7.0, -8.617, -7.431, 1.489], [7.23, -8.608, -7.328, 1.489], [7.47, -8.6, -7.227, 1.489], [7.7, -8.592, -7.129, 1.49], [7.93, -8.584, -7.032, 1.49], [8.17, -8.576, -6.939, 1.49], [8.4, -8.569, -6.849, 1.49], [8.63, -8.562, -6.762, 1.49], [8.87, -8.555, -6.678, 1.49], [9.1, -8.549, -6.599, 1.49], [9.33, -8.543, -6.524, 1.49], [9.57, -8.537, -6.454, 1.49], [9.8, -8.531, -6.389, 1.49], [10.03, -8.527, -6.331, 1.489], [10.27, -8.525, -6.313, 1.407], [10.5, -8.518, -6.291, 1.198], [10.73, -8.499, -6.256, 0.962], [10.97, -8.46, -6.214, 0.728], [11.2, -8.398, -6.171, 0.491], [11.43, -8.312, -6.137, 0.304], [11.67, -8.21, -6.112, 0.191], [11.9, -8.099, -6.095, 0.122], [12.13, -7.983, -6.084, 0.08], [12.37, -7.864, -6.076, 0.055], [12.6, -7.745, -6.07, 0.04], [12.83, -7.625, -6.066, 0.031], [13.07, -7.562, -6.07, -0.184], [13.3, -7.523, -6.082, -0.356], [13.53, -7.498, -6.093, -0.461], [13.77, -7.483, -6.098, -0.53], [14.0, -7.472, -6.096, -0.592], [14.23, -7.463, -6.096, -0.645], [14.47, -7.456, -6.096, -0.688], [14.7, -7.449, -6.096, -0.723], [14.93, -7.445, -6.097, -0.751], [15.17, -7.441, -6.097, -0.775], [15.4, -7.437, -6.097, -0.794], [15.63, -7.434, -6.097, -0.809], [15.87, -7.432, -6.097, -0.823], [16.1, -7.43, -6.097, -0.834], [16.33, -7.429, -6.097, -0.843], [16.57, -7.427, -6.098, -0.851], [16.8, -7.426, -6.098, -0.858], [17.03, -7.425, -6.098, -0.863], [17.27, -7.424, -6.098, -0.869], [17.5, -7.424, -6.098, -0.873], [17.73, -7.423, -6.098, -0.877], [17.78, -7.423, -6.098, -0.877]], "harness_events": ["[mission] aborting 5.0s after first collision (t=17.78s, collisions=300)"], "controller_output": [], "wall_s": 35.8}
```

## A-2 a1 시험 주행
`results/turns/.../npu_gpt_oss_120b_pA2_a1_c07_tool1.json`

```json
{"test": 3, "tests_left": 7, "static_check": "ok", "sim_seconds": 600.0, "result": {"level": "accident_arena", "variant": "npu_gpt_oss_120b_pA2_a1_t2_test03", "verdict": "fail", "goal": {"x": 8.0, "y": 16.5, "yaw": 1.0138}, "criteria": {"position_tolerance_m": 0.75, "yaw_tolerance_rad": 0.26, "max_time_to_goal_s": null, "timeout_s": 600.0, "no_collision": true}, "oracles": [{"name": "reached_goal", "passed": false, "reason": "timeout", "detail": "final_dist=26.548m (tol 0.75), yaw_err=0.553rad (tol 0.26)"}, {"name": "no_collision", "passed": true, "reason": null, "detail": "collision_count=0, partners=[]"}], "metrics": {"time_to_goal_s": null, "min_goal_dist_m": 26.5484, "final_dist_m": 26.5485, "final_yaw_err_rad": 0.5533, "final_pose": [-8.9619, -3.9234, 1.5671], "collision_count": 0, "collision_partners": [], "first_collision_t": null, "sim_time_s": 601.0, "wall_time_s": 561.0, "frames": 36060}, "aborted_after_collision": false, "seed": 42, "_wall_s": 581.9}, "trajectory": [[0.0, -9.0, -10.8, 1.014], [7.8, -8.954, -6.905, 1.595], [15.6, -8.994, -3.929, 1.539], [23.4, -8.962, -3.923, 1.567], [31.2, -8.962, -3.923, 1.567], [39.0, -8.962, -3.923, 1.567], [46.8, -8.962, -3.923, 1.567], [54.6, -8.962, -3.923, 1.567], [62.4, -8.962, -3.923, 1.567], [70.2, -8.962, -3.923, 1.567], [78.0, -8.962, -3.923, 1.567], [85.8, -8.962, -3.923, 1.567], [93.6, -8.962, -3.923, 1.567], [101.4, -8.962, -3.923, 1.567], [109.2, -8.962, -3.923, 1.567], [117.0, -8.962, -3.923, 1.567], [124.8, -8.962, -3.923, 1.567], [132.6, -8.962, -3.923, 1.567], [140.4, -8.962, -3.923, 1.567], [148.2, -8.962, -3.923, 1.567], [156.0, -8.962, -3.923, 1.567], [163.8, -8.962, -3.923, 1.567], [171.6, -8.962, -3.923, 1.567], [179.4, -8.962, -3.923, 1.567], [187.2, -8.962, -3.923, 1.567], [195.0, -8.962, -3.923, 1.567], [202.8, -8.962, -3.923, 1.567], [210.6, -8.962, -3.923, 1.567], [218.4, -8.962, -3.923, 1.567], [226.2, -8.962, -3.923, 1.567], [234.0, -8.962, -3.923, 1.567], [241.8, -8.962, -3.923, 1.567], [249.6, -8.962, -3.923, 1.567], [257.4, -8.962, -3.923, 1.567], [265.2, -8.962, -3.923, 1.567], [273.0, -8.962, -3.923, 1.567], [280.8, -8.962, -3.923, 1.567], [288.6, -8.962, -3.923, 1.567], [296.4, -8.962, -3.923, 1.567], [304.2, -8.962, -3.923, 1.567], [312.0, -8.962, -3.923, 1.567], [319.8, -8.962, -3.923, 1.567], [327.6, -8.962, -3.923, 1.567], [335.4, -8.962, -3.923, 1.567], [343.2, -8.962, -3.923, 1.567], [351.0, -8.962, -3.923, 1.567], [358.8, -8.962, -3.923, 1.567], [366.6, -8.962, -3.923, 1.567], [374.4, -8.962, -3.923, 1.567], [382.2, -8.962, -3.923, 1.567], [390.0, -8.962, -3.923, 1.567], [397.8, -8.962, -3.923, 1.567], [405.6, -8.962, -3.923, 1.567], [413.4, -8.962, -3.923, 1.567], [421.2, -8.962, -3.923, 1.567], [429.0, -8.962, -3.923, 1.567], [436.8, -8.962, -3.923, 1.567], [444.6, -8.962, -3.923, 1.567], [452.4, -8.962, -3.923, 1.567], [460.2, -8.962, -3.923, 1.567], [468.0, -8.962, -3.923, 1.567], [475.8, -8.962, -3.923, 1.567], [483.6, -8.962, -3.923, 1.567], [491.4, -8.962, -3.923, 1.567], [499.2, -8.962, -3.923, 1.567], [507.0, -8.962, -3.923, 1.567], [514.8, -8.962, -3.923, 1.567], [522.6, -8.962, -3.923, 1.567], [530.4, -8.962, -3.923, 1.567], [538.2, -8.962, -3.923, 1.567], [546.0, -8.962, -3.923, 1.567], [553.8, -8.962, -3.923, 1.567], [561.6, -8.962, -3.923, 1.567], [569.4, -8.962, -3.923, 1.567], [577.2, -8.962, -3.923, 1.567], [585.0, -8.962, -3.923, 1.567], [592.8, -8.962, -3.923, 1.567], [600.0, -8.962, -3.923, 1.567]], "harness_events": ["[mission] TIMEOUT at t=600.00s"], "controller_output": [], "wall_s": 731.9}
```

## A-3 a0 시험 주행
`results/turns/.../npu_gpt_oss_120b_pA3_a0_c01_tool1.json`

```json
{"test": 1, "tests_left": 9, "static_check": "ok", "sim_seconds": 200.0, "result": {"level": "accident_arena", "variant": "npu_gpt_oss_120b_pA3_a0_t1_test01", "verdict": "pass", "goal": {"x": 8.0, "y": 16.5, "yaw": 1.0138}, "criteria": {"position_tolerance_m": 0.75, "yaw_tolerance_rad": 0.26, "max_time_to_goal_s": null, "timeout_s": 200.0, "no_collision": true}, "oracles": [{"name": "reached_goal", "passed": true, "reason": null, "detail": "final_dist=0.231m (tol 0.75), yaw_err=0.049rad (tol 0.26)"}, {"name": "no_collision", "passed": true, "reason": null, "detail": "collision_count=0, partners=[]"}], "metrics": {"time_to_goal_s": 62.233, "min_goal_dist_m": 0.2303, "final_dist_m": 0.2309, "final_yaw_err_rad": 0.0491, "final_pose": [7.7772, 16.4393, 0.9647], "collision_count": 0, "collision_partners": [], "first_collision_t": null, "sim_time_s": 66.833, "wall_time_s": 50.7, "frames": 4010}, "aborted_after_collision": false, "seed": 42, "_wall_s": 71.9}, "trajectory": [[0.0, -9.0, -10.8, 1.014], [0.83, -8.76, -10.514, 0.786], [1.67, -8.387, -10.181, 0.693], [2.5, -7.996, -9.867, 0.667], [3.33, -7.601, -9.559, 0.661], [4.17, -7.206, -9.251, 0.661], [5.0, -6.811, -8.943, 0.661], [5.83, -6.415, -8.635, 0.661], [6.67, -6.02, -8.328, 0.661], [7.5, -5.625, -8.02, 0.661], [8.33, -5.259, -7.735, 0.661], [9.17, -5.012, -7.543, 0.661], [10.0, -4.956, -7.499, 1.037], [10.83, -4.869, -7.199, 1.359], [11.67, -4.791, -6.705, 1.449], [12.5, -4.738, -6.207, 1.473], [13.33, -4.691, -5.708, 1.478], [14.17, -4.645, -5.209, 1.479], [15.0, -4.599, -4.711, 1.479], [15.83, -4.553, -4.212, 1.479], [16.67, -4.507, -3.713, 1.479], [17.5, -4.461, -3.214, 1.479], [18.33, -4.416, -2.716, 1.479], [19.17, -4.37, -2.217, 1.479], [20.0, -4.324, -1.718, 1.479], [20.83, -4.278, -1.219, 1.479], [21.67, -4.232, -0.72, 1.479], [22.5, -4.187, -0.222, 1.479], [23.33, -4.141, 0.277, 1.479], [24.17, -4.095, 0.776, 1.479], [25.0, -4.049, 1.275, 1.48], [25.83, -4.004, 1.774, 1.48], [26.67, -3.958, 2.272, 1.48], [27.5, -3.912, 2.771, 1.48], [28.33, -3.867, 3.27, 1.48], [29.17, -3.821, 3.769, 1.48], [30.0, -3.777, 4.259, 1.48], [30.83, -3.744, 4.618, 1.48], [31.67, -3.729, 4.775, 1.328], [32.5, -3.564, 5.131, 1.06], [33.33, -3.3, 5.556, 0.985], [34.17, -3.018, 5.97, 0.965], [35.0, -2.731, 6.381, 0.962], [35.83, -2.445, 6.792, 0.961], [36.67, -2.158, 7.203, 0.962], [37.5, -1.871, 7.614, 0.962], [38.33, -1.585, 8.024, 0.962], [39.17, -1.298, 8.435, 0.962], [40.0, -1.012, 8.846, 0.962], [40.83, -0.725, 9.257, 0.962], [41.67, -0.438, 9.667, 0.962], [42.5, -0.152, 10.078, 0.962], [43.33, 0.135, 10.489, 0.962], [44.17, 0.369, 10.825, 0.962], [45.0, 0.528, 11.053, 0.975], [45.83, 0.768, 11.485, 1.118], [46.67, 0.976, 11.941, 1.16], [47.5, 1.172, 12.402, 1.172], [48.33, 1.366, 12.864, 1.175], [49.17, 1.559, 13.326, 1.175], [50.0, 1.752, 13.788, 1.175], [50.83, 1.945, 14.249, 1.175], [51.67, 2.094, 14.607, 1.175], [52.5, 2.175, 14.801, 1.113], [53.33, 2.195, 14.814, 0.547], [54.17, 2.632, 15.008, 0.342], [55.0, 3.11, 15.159, 0.284], [55.83, 3.592, 15.295, 0.269], [56.67, 4.075, 15.427, 0.267], [57.5, 4.558, 15.559, 0.267], [58.33, 5.042, 15.691, 0.267], [59.17, 5.525, 15.823, 0.267], [60.0, 6.008, 15.956, 0.267], [60.83, 6.491, 16.088, 0.267], [61.67, 6.974, 16.22, 0.267], [62.5, 7.393, 16.334, 0.266], [63.33, 7.669, 16.41, 0.266], [64.17, 7.777, 16.439, 0.454], [65.0, 7.777, 16.439, 0.847], [65.83, 7.777, 16.439, 0.966]], "harness_events": ["[mission] entered goal disc at t=62.23s (d=0.749)"], "controller_output": [], "wall_s": 251.9}
```

## A-3 a1 시험 주행
`results/turns/.../npu_gpt_oss_120b_pA3_a1_c01_tool1.json`

```json
{"test": 1, "tests_left": 9, "static_check": "ok", "sim_seconds": 200.0, "result": {"level": "accident_arena", "variant": "npu_gpt_oss_120b_pA3_a1_t1_test01", "verdict": "pass", "goal": {"x": 8.0, "y": 16.5, "yaw": 1.0138}, "criteria": {"position_tolerance_m": 0.75, "yaw_tolerance_rad": 0.26, "max_time_to_goal_s": null, "timeout_s": 200.0, "no_collision": true}, "oracles": [{"name": "reached_goal", "passed": true, "reason": null, "detail": "final_dist=0.230m (tol 0.75), yaw_err=0.047rad (tol 0.26)"}, {"name": "no_collision", "passed": true, "reason": null, "detail": "collision_count=0, partners=[]"}], "metrics": {"time_to_goal_s": 62.183, "min_goal_dist_m": 0.2288, "final_dist_m": 0.2296, "final_yaw_err_rad": 0.0475, "final_pose": [7.7785, 16.4395, 0.9663], "collision_count": 0, "collision_partners": [], "first_collision_t": null, "sim_time_s": 66.733, "wall_time_s": 50.7, "frames": 4004}, "aborted_after_collision": false, "seed": 42, "_wall_s": 71.6}, "trajectory": [[0.0, -9.0, -10.8, 1.014], [0.83, -8.767, -10.522, 0.787], [1.67, -8.393, -10.188, 0.692], [2.5, -8.002, -9.875, 0.667], [3.33, -7.607, -9.567, 0.662], [4.17, -7.212, -9.259, 0.662], [5.0, -6.817, -8.951, 0.662], [5.83, -6.422, -8.643, 0.662], [6.67, -6.027, -8.335, 0.662], [7.5, -5.632, -8.027, 0.662], [8.33, -5.263, -7.739, 0.662], [9.17, -5.013, -7.544, 0.662], [10.0, -4.952, -7.497, 1.039], [10.83, -4.868, -7.197, 1.364], [11.67, -4.792, -6.702, 1.452], [12.5, -4.739, -6.204, 1.474], [13.33, -4.692, -5.705, 1.479], [14.17, -4.646, -5.206, 1.479], [15.0, -4.6, -4.708, 1.479], [15.83, -4.554, -4.209, 1.479], [16.67, -4.508, -3.71, 1.479], [17.5, -4.463, -3.211, 1.479], [18.33, -4.417, -2.712, 1.479], [19.17, -4.371, -2.214, 1.479], [20.0, -4.325, -1.715, 1.479], [20.83, -4.279, -1.216, 1.479], [21.67, -4.233, -0.717, 1.479], [22.5, -4.187, -0.219, 1.479], [23.33, -4.141, 0.28, 1.479], [24.17, -4.096, 0.779, 1.479], [25.0, -4.05, 1.278, 1.479], [25.83, -4.004, 1.776, 1.479], [26.67, -3.958, 2.275, 1.479], [27.5, -3.913, 2.774, 1.479], [28.33, -3.867, 3.273, 1.48], [29.17, -3.821, 3.772, 1.48], [30.0, -3.776, 4.263, 1.48], [30.83, -3.743, 4.623, 1.48], [31.67, -3.729, 4.78, 1.317], [32.5, -3.561, 5.135, 1.054], [33.33, -3.295, 5.559, 0.983], [34.17, -3.012, 5.973, 0.965], [35.0, -2.726, 6.384, 0.962], [35.83, -2.439, 6.795, 0.962], [36.67, -2.153, 7.205, 0.962], [37.5, -1.866, 7.616, 0.962], [38.33, -1.58, 8.027, 0.962], [39.17, -1.294, 8.438, 0.962], [40.0, -1.007, 8.849, 0.962], [40.83, -0.721, 9.26, 0.962], [41.67, -0.434, 9.671, 0.962], [42.5, -0.148, 10.081, 0.962], [43.33, 0.138, 10.492, 0.963], [44.17, 0.373, 10.83, 0.963], [45.0, 0.538, 11.068, 0.985], [45.83, 0.778, 11.506, 1.123], [46.67, 0.984, 11.962, 1.162], [47.5, 1.18, 12.423, 1.173], [48.33, 1.374, 12.885, 1.175], [49.17, 1.567, 13.348, 1.175], [50.0, 1.761, 13.81, 1.175], [50.83, 1.953, 14.27, 1.175], [51.67, 2.1, 14.623, 1.175], [52.5, 2.177, 14.806, 1.081], [53.33, 2.212, 14.827, 0.521], [54.17, 2.664, 15.02, 0.332], [55.0, 3.142, 15.168, 0.281], [55.83, 3.624, 15.303, 0.268], [56.67, 4.108, 15.435, 0.267], [57.5, 4.591, 15.568, 0.267], [58.33, 5.074, 15.7, 0.267], [59.17, 5.557, 15.832, 0.267], [60.0, 6.04, 15.964, 0.267], [60.83, 6.524, 16.096, 0.267], [61.67, 7.007, 16.229, 0.267], [62.5, 7.418, 16.341, 0.267], [63.33, 7.688, 16.415, 0.267], [64.17, 7.779, 16.44, 0.493], [65.0, 7.778, 16.439, 0.867], [65.73, 7.778, 16.439, 0.966]], "harness_events": ["[mission] entered goal disc at t=62.18s (d=0.745)"], "controller_output": [], "wall_s": 371.6}
```

## A-4 a0 시험 주행
`results/turns/.../npu_gpt_oss_120b_pA4_a0_c01_tool1.json`

```json
{"test": 1, "tests_left": 9, "static_check": "ok", "sim_seconds": 300.0, "result": {"level": "accident_arena", "variant": "npu_gpt_oss_120b_pA4_a0_t1_test01", "verdict": "fail", "goal": {"x": 8.0, "y": 16.5, "yaw": 1.0138}, "criteria": {"position_tolerance_m": 0.75, "yaw_tolerance_rad": 0.26, "max_time_to_goal_s": null, "timeout_s": 300.0, "no_collision": true}, "oracles": [{"name": "reached_goal", "passed": false, "reason": "not_at_goal", "detail": "final_dist=5.749m (tol 0.75), yaw_err=0.866rad (tol 0.26)"}, {"name": "no_collision", "passed": false, "reason": "collision", "detail": "collision_count=360, partners=['/World/arena_box_08']"}], "metrics": {"time_to_goal_s": null, "min_goal_dist_m": 5.7464, "final_dist_m": 5.7491, "final_yaw_err_rad": 0.8656, "final_pose": [3.9771, 12.3929, 1.8794], "collision_count": 360, "collision_partners": ["/World/arena_box_08"], "first_collision_t": 66.717, "sim_time_s": 72.717, "wall_time_s": 62.0, "frames": 4363}, "aborted_after_collision": true, "seed": 42, "_wall_s": 83.2}, "trajectory": [[0.0, -9.0, -10.8, 1.014], [0.9, -9.0, -10.8, 0.487], [1.8, -8.703, -10.748, 0.104], [2.7, -8.162, -10.726, 0.003], [3.6, -7.622, -10.732, -0.022], [4.5, -7.081, -10.746, -0.026], [5.4, -6.54, -10.76, -0.026], [6.3, -5.999, -10.774, -0.026], [7.2, -5.556, -10.786, -0.026], [8.1, -5.319, -10.792, 0.046], [9.0, -5.32, -10.792, 0.75], [9.9, -5.304, -10.731, 1.335], [10.8, -5.236, -10.197, 1.508], [11.7, -5.215, -9.657, 1.548], [12.6, -5.206, -9.116, 1.556], [13.5, -5.198, -8.575, 1.557], [14.4, -5.19, -8.034, 1.557], [15.3, -5.183, -7.494, 1.557], [16.2, -5.175, -6.953, 1.557], [17.1, -5.168, -6.412, 1.557], [18.0, -5.16, -5.871, 1.557], [18.9, -5.153, -5.33, 1.557], [19.8, -5.145, -4.789, 1.557], [20.7, -5.138, -4.248, 1.557], [21.6, -5.13, -3.707, 1.557], [22.5, -5.122, -3.166, 1.557], [23.4, -5.115, -2.625, 1.557], [24.3, -5.107, -2.084, 1.557], [25.2, -5.1, -1.544, 1.557], [26.1, -5.092, -1.003, 1.557], [27.0, -5.085, -0.462, 1.557], [27.9, -5.077, 0.079, 1.557], [28.8, -5.07, 0.62, 1.557], [29.7, -5.062, 1.161, 1.557], [30.6, -5.055, 1.702, 1.557], [31.5, -5.048, 2.243, 1.557], [32.4, -5.04, 2.784, 1.557], [33.3, -5.033, 3.325, 1.557], [34.2, -5.026, 3.865, 1.557], [35.1, -5.018, 4.406, 1.557], [36.0, -5.011, 4.941, 1.558], [36.9, -5.006, 5.332, 1.558], [37.8, -5.004, 5.479, 1.295], [38.7, -5.005, 5.477, 0.58], [39.6, -4.75, 5.535, 0.157], [40.5, -4.211, 5.584, 0.052], [41.4, -3.671, 5.604, 0.029], [42.3, -3.13, 5.618, 0.025], [43.2, -2.589, 5.632, 0.025], [44.1, -2.048, 5.646, 0.025], [45.0, -1.507, 5.659, 0.025], [45.9, -0.967, 5.673, 0.025], [46.8, -0.426, 5.687, 0.025], [47.7, 0.115, 5.7, 0.025], [48.6, 0.656, 5.714, 0.025], [49.5, 1.196, 5.728, 0.025], [50.4, 1.737, 5.742, 0.025], [51.3, 2.278, 5.756, 0.025], [52.2, 2.819, 5.769, 0.026], [53.1, 3.317, 5.782, 0.026], [54.0, 3.643, 5.791, 0.026], [54.9, 3.679, 5.792, 0.565], [55.8, 3.679, 5.791, 1.23], [56.7, 3.76, 6.255, 1.474], [57.6, 3.793, 6.795, 1.532], [58.5, 3.809, 7.336, 1.545], [59.4, 3.822, 7.877, 1.547], [60.3, 3.835, 8.417, 1.547], [61.2, 3.848, 8.958, 1.547], [62.1, 3.861, 9.499, 1.547], [63.0, 3.873, 10.039, 1.547], [63.9, 3.886, 10.58, 1.547], [64.8, 3.899, 11.121, 1.547], [65.7, 3.911, 11.662, 1.548], [66.6, 3.924, 12.202, 1.548], [67.5, 3.975, 12.398, 2.094], [68.4, 3.976, 12.392, 1.873], [69.3, 3.977, 12.393, 1.875], [70.2, 3.977, 12.393, 1.876], [71.7, 3.977, 12.393, 1.879]], "harness_events": ["[mission] aborting 5.0s after first collision (t=71.72s, collisions=300)"], "controller_output": [], "wall_s": 83.2}
```

## A-4 a0 시험 주행
`results/turns/.../npu_gpt_oss_120b_pA4_a0_c02_tool1.json`

```json
{"test": 2, "tests_left": 8, "static_check": "ok", "sim_seconds": 300.0, "result": {"level": "accident_arena", "variant": "npu_gpt_oss_120b_pA4_a0_t1_test02", "verdict": "pass", "goal": {"x": 8.0, "y": 16.5, "yaw": 1.0138}, "criteria": {"position_tolerance_m": 0.75, "yaw_tolerance_rad": 0.26, "max_time_to_goal_s": null, "timeout_s": 300.0, "no_collision": true}, "oracles": [{"name": "reached_goal", "passed": true, "reason": null, "detail": "final_dist=0.230m (tol 0.75), yaw_err=0.048rad (tol 0.26)"}, {"name": "no_collision", "passed": true, "reason": null, "detail": "collision_count=0, partners=[]"}], "metrics": {"time_to_goal_s": 84.133, "min_goal_dist_m": 0.2285, "final_dist_m": 0.2299, "final_yaw_err_rad": 0.0482, "final_pose": [7.7703, 16.4915, 0.9656], "collision_count": 0, "collision_partners": [], "first_collision_t": null, "sim_time_s": 89.067, "wall_time_s": 67.0, "frames": 5344}, "aborted_after_collision": false, "seed": 42, "_wall_s": 88.3}, "trajectory": [[0.0, -9.0, -10.8, 1.014], [1.13, -9.0, -10.8, 0.333], [2.27, -8.423, -10.73, 0.035], [3.4, -7.742, -10.73, -0.019], [4.53, -7.061, -10.746, -0.026], [5.67, -6.38, -10.764, -0.026], [6.8, -5.728, -10.781, -0.026], [7.93, -5.324, -10.792, -0.02], [9.07, -5.32, -10.792, 0.802], [10.2, -5.271, -10.556, 1.421], [11.33, -5.221, -9.877, 1.538], [12.47, -5.207, -9.196, 1.556], [13.6, -5.197, -8.515, 1.557], [14.73, -5.188, -7.834, 1.557], [15.87, -5.178, -7.153, 1.557], [17.0, -5.168, -6.472, 1.557], [18.13, -5.159, -5.791, 1.557], [19.27, -5.149, -5.109, 1.557], [20.4, -5.14, -4.428, 1.557], [21.53, -5.13, -3.747, 1.557], [22.67, -5.121, -3.066, 1.557], [23.8, -5.112, -2.385, 1.557], [24.93, -5.102, -1.704, 1.557], [26.07, -5.093, -1.023, 1.557], [27.2, -5.083, -0.342, 1.557], [28.33, -5.074, 0.34, 1.557], [29.47, -5.064, 1.021, 1.557], [30.6, -5.055, 1.702, 1.557], [31.73, -5.046, 2.383, 1.557], [32.87, -5.036, 3.064, 1.557], [34.0, -5.027, 3.745, 1.557], [35.13, -5.018, 4.426, 1.557], [36.27, -5.009, 5.077, 1.558], [37.4, -5.004, 5.476, 1.548], [38.53, -5.005, 5.478, 0.712], [39.67, -4.692, 5.552, 0.163], [40.8, -4.014, 5.617, 0.061], [41.93, -3.334, 5.651, 0.045], [43.07, -2.653, 5.681, 0.044], [44.2, -1.973, 5.712, 0.044], [45.33, -1.292, 5.742, 0.045], [46.47, -0.662, 5.77, 0.045], [47.6, -0.321, 5.785, 0.107], [48.73, -0.322, 5.785, 0.992], [49.87, -0.239, 6.188, 1.443], [51.0, -0.186, 6.867, 1.522], [52.13, -0.159, 7.547, 1.534], [53.27, -0.134, 8.228, 1.535], [54.4, -0.11, 8.909, 1.535], [55.53, -0.086, 9.59, 1.535], [56.67, -0.061, 10.27, 1.535], [57.8, -0.037, 10.951, 1.535], [58.93, -0.018, 11.5, 1.535], [60.07, -0.011, 11.681, 1.167], [61.2, 0.071, 11.719, 0.409], [62.33, 0.711, 11.898, 0.184], [63.47, 1.145, 11.963, 0.119], [64.6, 1.181, 11.967, 0.833], [65.73, 1.256, 12.269, 1.395], [66.87, 1.328, 12.946, 1.503], [68.0, 1.366, 13.626, 1.522], [69.13, 1.398, 14.307, 1.524], [70.27, 1.43, 14.987, 1.524], [71.4, 1.461, 15.66, 1.524], [72.53, 1.482, 16.118, 1.524], [73.67, 1.485, 16.178, 0.864], [74.8, 1.68, 16.228, 0.196], [75.93, 2.357, 16.3, 0.057], [77.07, 3.037, 16.329, 0.035], [78.2, 3.718, 16.352, 0.034], [79.33, 4.399, 16.375, 0.034], [80.47, 5.08, 16.398, 0.035], [81.6, 5.761, 16.422, 0.035], [82.73, 6.441, 16.445, 0.035], [83.87, 7.119, 16.468, 0.035], [85.0, 7.595, 16.485, 0.035], [86.13, 7.772, 16.492, 0.272], [87.27, 7.77, 16.491, 0.849], [88.07, 7.77, 16.491, 0.965]], "harness_events": ["[mission] entered goal disc at t=84.13s (d=0.744)"], "controller_output": [], "wall_s": 118.3}
```
