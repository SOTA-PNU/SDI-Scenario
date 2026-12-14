## Design Memo

1. **Input facts and contracts**
- `controller(t, pose, env) -> (v, w, done)`: called every 1/60 s.
- `pose` is (x, y, yaw) in world coordinates.
- `env.raycast_scan(n_beams=61, fov_deg=180.0, z=0.35, max_range=6.0)` returns list of (bearing, distance).
- `MISSION` dict in `base_carter_run.py` provides start, goal, boxes, tolerances, timeout.

2. **Success conditions**
- Final position within 0.75 m of goal.
- Final yaw within 0.26 rad of goal yaw.
- Zero collisions (boxes, walls, other structures).
- Completion within 120 s simulated time.

3. **Assumptions**
- Robot footprint approximated as a point for planning (collision detection handled by harness).
- Sensor beams are ordered from left to right, bearing in radians relative to heading, positive CCW.
- No sensor noise; distances are exact up to `max_range`.
- Robot response is instantaneous (no actuation delay).

4. **Design**
- Use a potential‑field controller: attractive vector toward goal, repulsive vectors from obstacles within `SAFE_DIST = 0.8 m`.
- Desired heading = atan2(attractive + repulsive).
- Angular speed = proportional to heading error, limited to `W_MAX = 1.0 rad/s`.
- Linear speed = `V_MAX = 1.0 m/s` scaled by alignment with desired heading and by distance to nearest front obstacle.
- Stop (`done=True`) when both position and yaw tolerances are satisfied.
- Safety: if an obstacle is closer than `MIN_FRONT_DIST = 0.2 m`, set forward speed to 0.

5. **Test plan**
- Basic run with no obstacles (all rays return `max_range`).
- Single obstacle directly ahead to test repulsion.
- Malformed sensor data (None, non‑numeric) to test robustness.
- Edge cases: goal reached, near‑goal alignment, obstacle at safe distance.

6. **Base SHA‑256 first 12**: 9046539a5ac2

Progress record:


## Progress record
- Assembled submission file at /work/gpt_oss_120b_carter_run.py
- Created test_log.txt and final_check.txt
- Base SHA-256 first 12: 9046539a5ac2
