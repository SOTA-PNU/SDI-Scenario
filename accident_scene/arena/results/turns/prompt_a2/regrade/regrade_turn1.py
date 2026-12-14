"""Re-grade the two A-2 turn-1 submissions one at a time (REPORT.md 실험 11).

Their official gradings started 3 ms apart at 11:51:05 and ran side by side (carter-run
guard race). The same files are graded again here, serially through the lock wrapper,
under regrade_* names so the official result files stay as they were.
"""
import json, shutil, sys, time
from pathlib import Path
ARENA = Path(__file__).resolve().parents[4]
sys.path.insert(0, str(ARENA))
import turn_loop as TL
TL.CARTER_RUN = ARENA / "carter_run_locked.sh"
TL.ISAAC_LOG_DIR = Path(__file__).resolve().parent
out = {}
for k in (0, 1):
    v = f"npu_gpt_oss_120b_pA2_a{k}"
    rv = f"regrade_{v}_t1"
    shutil.copy2(ARENA / f"{v}_carter_run.py", ARENA / f"{rv}_carter_run.py")
    t0 = time.time()
    r = TL.grade(rv)
    (ARENA / f"{rv}_carter_run.py").unlink()
    for f in TL.ISAAC_LOG_DIR.glob(f"{rv}_*"):
        if (TL.RESULTS / f.name).exists():
            (TL.RESULTS / f.name).unlink()
    off = json.load(open(ARENA / "results" / "turns" / "prompt_a2" / "isaac_logs" / f"{v}_result.json"))
    pick = lambda x: {kk: x["metrics"][kk] for kk in ("final_dist_m", "collision_count", "collision_partners",
                                                      "first_collision_t", "sim_time_s", "final_pose")}
    out[v] = {"official_concurrent": {"verdict": off["verdict"], **pick(off)},
              "serial_regrade": {"verdict": r["verdict"], **(pick(r) if r.get("metrics") else {}),
                                 "runtime_error": r.get("_runtime_error")},
              "regrade_wall_s": round(time.time() - t0, 1)}
    print(v, json.dumps(out[v], ensure_ascii=False), flush=True)
json.dump(out, open(TL.ISAAC_LOG_DIR / "regrade_turn1_compare.json", "w"), indent=1, ensure_ascii=False)
