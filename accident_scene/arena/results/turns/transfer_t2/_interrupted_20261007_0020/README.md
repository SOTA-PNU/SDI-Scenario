# T2 a1 — 1회차 도중 중단 (2026-10-07 00:20)

- 원인: NPU SSH 터널 끊김(`http.client.RemoteDisconnected`). 같은 시각 T2·T3 실행 7개가 모두 멈췄다.
- a1은 1회차의 첫 호출(1,306 s, 출력 8,296 tok, 추론 7,195 tok)에서 도구를 1회 호출(cell 1, 3,331자, exit 0)하고, 두 번째 호출을 기다리던 중 끊겼다. 판정까지 간 회차는 없다.
- 보관물: `npu_gpt_oss_120b_t2_a1_call01_raw.json`(첫 호출 응답), `npu_gpt_oss_120b_t2_a1.log`, `npu_t2_a1_work/.cells/cell_001.py`(실행한 코드).
- 처리: 판정된 회차가 없으므로 a1은 1회차부터 새로 시작한다(새 코드: 회차별 상태 저장, 서버가 돌아올 때까지 기다린 뒤 재요청).
- a0·a2는 1회차 판정이 끝난 뒤(둘 다 FAIL, 도구 0회) 2회차 첫 호출 중 끊겼다. 1회차에 도구를 쓰지 않아 대화가 저장 파일만으로 정해지므로, `analysis/rebuild_t2_state.py`로 2회차 시작 상태를 재구성해 2회차부터 이어 간다(재구성 근거는 각 `_turns.json`의 `state_rebuilt`).
