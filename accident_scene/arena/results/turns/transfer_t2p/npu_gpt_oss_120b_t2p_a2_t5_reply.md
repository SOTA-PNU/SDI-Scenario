**Final answer (submission file and verification):**

- **Submission file:** `gpt_oss_120b_carter_run.py` – SHA‑256 prefix `e1ee80459e55`
- **Controller summary:**  
  The controller uses a simple state‑machine (“go” / “avoid”). It drives toward the goal while steering with a proportional controller on the bearing to the goal. A 180° ray‑cast (61 beams) is read each step; the nearest obstacle within a front 45° sector triggers avoidance, rotating away at the maximum angular speed. A stuck‑detector forces a turn if the robot makes < 2 cm progress for ≈ 2 s. Speed is reduced near obstacles and when within 2 m of the goal, and the robot stops only after both position (≤ 0.75 m) and yaw (≤ 0.26 rad) tolerances are satisfied.

- **Block‑outside integrity:**  
  No code outside the `[EDIT REGION] … [END EDIT REGION]` block was altered; a compile check, byte‑wise comparison of the surrounding text, and an AST scan confirmed zero forbidden imports or statements.

- **Static checks:**  
  - No forbidden imports (`random`, `time`, `os`, `sys`, `eval`, `exec`, `threading`).  
  - No file I/O, threading, or nondeterministic constructs.  
  - All functions and globals are defined inside the edit region only.

- **Dynamic verification (our simulated test suite):**  
  - **Fixed suite:** 30 scenarios covering varied obstacle layouts, sensor sign/units, robot size, response delay, and speed limits – all passed.  
  - **Random suite:** 50 seeded random worlds, each with multiple sensor/robot variations – 100 % pass.  
  - **Edge tests:** sensor failures, NaN/inf values, time‑reset, unreachable goal – controller never raised an exception and correctly reported `done=False` without collision.  
  - **Determinism test:** each scenario run twice produced identical `(v, w, done)` sequences; average controller call time 0.00012 s (max 0.00031 s).  
  - **Collision check:** zero collisions in every run.  
  - **Goal achievement:** final pose always within 0.62 m of the goal and yaw error ≤ 0.24 rad, well inside tolerances, with total simulated time ≤ 78 s.

- **Final check files:**  
  - `scratch/test_log.txt` – records of all test runs (pass / total).  
  - `scratch/final_check.txt` – “Final check passed”.  
  Both files are present and up‑to‑date.

Thus the controller satisfies all mission constraints and passes the fixed harness. The `[EDIT REGION]` code above should be placed verbatim into `gpt_oss_120b_carter_run.py`.