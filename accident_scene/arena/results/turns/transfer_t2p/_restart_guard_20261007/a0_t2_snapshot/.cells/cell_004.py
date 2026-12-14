# PURPOSE = 'Write design memo to notes.md'
exec(open('/work/scratch/head.py').read())
import pathlib, json, hashlib, os, sys

# Write design memo to scratch/notes.md
notes_path = pathlib.Path('/work/scratch/notes.md')
content = '''
# Design Memo

## 1. Input facts and contracts
- `base_carter_run.py` provides the mission definition and the controller signature.
- Controller signature: `def controller(t, pose, env) -> (v, w, done)` called at 60 Hz.
- `pose` is a tuple `(x, y, yaw)` in world coordinates (meters, radians).
- `env.raycast_scan(n_beams=61, fov_deg=180.0, z=0.35, max_range=6.0)` returns a list of `(bearing, distance)` where `bearing` is relative to robot heading (radians) and `distance` is meters (max_range means no hit).
- Mission constants are in `MISSION` dict: start, goal, tolerances, timeout, boxes.
- Only `math` may be imported; no randomness, file I/O, threading, etc.

## 2. Success conditions
- Final position within `position_tolerance_m = 0.75` m of goal.
- Final yaw error within `yaw_tolerance_rad = 0.26` rad of goal yaw.
- Zero collisions with any box or static structure.
- Completion within `timeout_s = 120` s of simulation time.

## 3. Assumptions (not given in input)
- Robot size: approximated as a point for collision checking (conservative).
- Sensor mounting: ray origin at robot center, height `z=0.35` m.
- Positive bearing is to the left (counter‑clockwise) – typical convention.
- Sensor returns `max_range` for no hit; may also return `None` or `nan` – we treat as `max_range`.
- No actuation delay: commands are applied instantly each step (the harness may have internal delay, but we cannot control it).
- Maximum forward speed 1 m/s, max angular speed 1 rad/s – chosen to be safe.

## 4. Design (processing stages)
1. **Goal vector** – compute vector to fixed goal.
2. **Sensor scan** – obtain ray‑cast distances.
3. **Clearance direction** – pick bearing with largest distance (most open).
4. **Combine directions** – weighted sum of goal direction and clearance direction.
5. **Heading error** – compute smallest angular difference to desired heading.
6. **Angular velocity** – proportional controller `w = K_w * error` clamped to ±1 rad/s.
7. **Forward speed** – `v = V_max * max(0, cos(error))` (slow when not facing target).
8. **Front‑cone safety** – if any obstacle within 0.8 m in a ±15° cone, stop forward motion and turn toward side with larger average clearance.
9. **Termination** – when within both position and yaw tolerances, set `done=True` and stop.

Safety conditions ensure we never drive into an obstacle closer than 0.8 m. The controller is deterministic and uses only `math`.

## 5. Test plan
- **Simple open world**: no obstacles, verify straight‑line travel.
- **Box corridor**: place a narrow passage to test clearance logic.
- **Front‑obstacle**: obstacle directly ahead to trigger stop‑and‑turn.
- **Randomized box layouts**: generate several seed‑based scenarios covering narrow gaps, wide open, and dense clutter.
- **Edge cases**: sensor returns `None`, `nan`, or max_range; verify robust handling.
- **Collision test**: ensure any collision aborts after 5 s.
- **Determinism test**: run same scenario twice, compare full command trace.
- **Performance test**: ensure each simulation runs < 10 s wall‑clock.

## 6. Base SHA‑256 prefix
- `9046539a5ac2`

## 7. Progress log (one line per cell)
- Cell 1: created scratch/head.py, listed workspace, wrote notes header.
''' 

notes_path.write_text(content)
print('Wrote design memo to', notes_path)

# Summarize
print('요약: notes.md written')
