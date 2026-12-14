#!/usr/bin/env bash
# C-4 2턴(분석과 검토 Claude Opus 5.5, 코더 gpt-oss-120b)의 채점 실행 3개를 사용자 방식으로 다시 녹화한다 (2026-11-27 사용자 요청).
# record_b5_pass_videos.sh 와 같은 방식이다: 채점 궤적 재생(로봇은 채점 궤적 위, M1-M5 는 arena_movers v1r 의 같은 seed),
# 제어기와 물리 없음, 위에서 본 정사영 카메라, 패스 트레이서 8 spp + OptiX, 1920x1080, 프레임당 0.3 s GPU 쉼, 15 fps 실시간.
# 교수님 덱 29번 슬라이드의 추종 시점 영상(record_final.sh, 다시 주행한 것)을 대신한다.
#   FRAMES_ROOT=<폴더> setsid nohup bash record_c4t2_replay.sh > <log> 2>&1 &
#   TEST_END_S=10 SEEDS=608347243 bash record_c4t2_replay.sh     # 그 시간까지만 찍는 시험 녹화 (<out>_test.mp4)
# 끝난 seed 는 건너뛴다. 서버가 꺼졌다 켜지면 사용자가 다시 걸라고 할 때만 다시 건다.
set -u
cd "$(dirname "$0")" || exit 1
REPO=$(cd ../.. && pwd)
FR=${FRAMES_ROOT:-$HOME/c4t2_replay_frames}
OUT=${OUT_DIR:-results/c4t2_videos}
EVERY=4
declare -A BATCH=([1884339750]=4 [293439935]=5 [326916588]=6)      # 덱의 배치 번호 (seed 대신 쓰는 번호)
log() { echo "$(date '+%F %T') $*"; }
mkdir -p "$FR" "$OUT"
tag=${TEST_END_S:+_test}
for s in ${SEEDS:-1884339750 293439935 326916588}; do
  v=c4t2_s$s
  traj=results/${v}_trajectory.csv; res=results/${v}_result.json
  out=$OUT/${v}_replay${tag}.mp4
  if [ -s "$out" ]; then log "$v: $out already there, skipped"; continue; fi
  end=${TEST_END_S:-$(python3 -c "import json,sys; print(json.load(open(sys.argv[1]))['metrics']['sim_time_s'])" "$res")}
  rec=rec_replay_${v}
  python3 analysis/c_b4_replay_runner.py "${v}_carter_run.py" "${rec}_carter_run.py" >/dev/null || { log "$v: runner not made"; continue; }
  rm -rf "${FR:?}/$v" "${FR:?}/${v}_annot"; mkdir -p "$FR/$v"
  log "$v: replay recording to $end s"
  guard=0; t0=$(date +%s)
  while true; do
    env -u CARTER_WHEEL_TOE_DEG -u CARTER_RECORD_VIEW CARTER_RECORD=1 CARTER_RECORD_EVERY=$EVERY CARTER_RECORD_SIZE=1920x1080 \
      CARTER_RECORD_DIR="$FR/$v" CARTER_REPO="$REPO" ARENA_MOVERS=v1r ARENA_MOVERS_SEED=$s REPLAY_PAUSE_S=0.3 \
      REPLAY_TRAJ="$PWD/$traj" REPLAY_END_S="$end" \
      ./carter_run_locked.sh "accident_scene/arena/${rec}_carter_run.py" > "$OUT/${v}${tag}.replay.carter-run.log" 2>&1 < /dev/null
    rc=$?
    [ $rc -ne 75 ] && break
    guard=$((guard + 1)); sleep 30
  done
  want=$(python3 -c "import sys; print(int(round(float(sys.argv[1]) * 60)) // $EVERY)" "$end")
  got=$(ls "$FR/$v" | wc -l)
  log "$v: $got/$want frames, $(( $(date +%s) - t0 )) s wall, rc=$rc, guard waits $guard"
  rm -f "${rec}_carter_run.py"
  # 재생 실행이 뽑은 장애물 배치가 채점 때 것과 같아야 한다 (같은 seed, 같은 속도와 위상)
  python3 - "$s" <<'PY' || { log "$v: movers differ from the graded run - frames kept, no video"; continue; }
import json, sys
s = sys.argv[1]
a = json.load(open(f"results/c4t2_s{s}_movers.json"))
b = json.load(open(f"results/rec_replay_c4t2_s{s}_movers.json"))
assert a["seed"] == b["seed"] and a["movers"] == b["movers"], "movers differ"
PY
  if [ "$got" -ne "$want" ]; then log "$v: frame count wrong - frames kept in $FR/$v"; continue; fi
  ARENA_MOVERS_SEED=$s ANNOT_EVERY=$EVERY ANNOT_MODE=arena ANNOT_LAYOUT=layout_v2.json ANNOT_MOVERS=v1r \
    ANNOT_CTRL="Claude Opus 5.5 + gpt-oss-120b coder  |  C-4, turn 2  |  배치 ${BATCH[$s]}  |  채점 궤적 재생" \
    python3 annotate_video.py "$FR/$v" "$res" "$traj" "$out" > "$OUT/${v}${tag}.annotate.log" 2>&1 < /dev/null \
    || { log "$v: annotate failed - frames kept, see $OUT/${v}${tag}.annotate.log"; continue; }
  python3 - "$v" "$s" "$traj" "$res" "$end" "$got" "$EVERY" "$OUT/${v}_replay${tag}.json" <<'PY'
import json, sys, time
v, seed, traj, res, end, n, every, out = sys.argv[1:9]
json.dump({"variant": v, "movers_seed": int(seed),
           "what": "replay of the graded run: robot on the graded trajectory, M1-M5 from arena_movers v1r with the graded seed",
           "trajectory": traj, "result": res, "end_s": float(end), "frames": int(n), "record_every": int(every),
           "render": "path tracer 8 spp + OptiX denoiser, orthographic top-down, 1920x1080, 0.3 s GPU pause per frame",
           "script": "record_c4t2_replay.sh", "recorded": time.strftime("%Y-%m-%d %H:%M")}, open(out, "w"), indent=1, ensure_ascii=False)
PY
  log "$v: video $out ($(du -h "$out" | cut -f1)), frames kept in $FR/$v"
done
log "done"
