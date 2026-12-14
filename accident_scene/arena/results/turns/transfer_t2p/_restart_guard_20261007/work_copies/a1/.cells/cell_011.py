# PURPOSE = 'Create simple simulator for controller testing'
exec(open('/work/scratch/head.py').read())

# Create a simple simulator that provides the required env.raycast_scan() method.
# It will use the boxes from MISSION for raycasting, but for now we implement a
# very simplified version that returns max_range for all beams (no obstacles).

import math
import json
from pathlib import Path

# Load mission data from base_carter_run.py (we only need start, goal, tolerances)
BASE_PATH = Path('/work/base_carter_run.py')
base_text = BASE_PATH.read_text()
# Extract the MISSION dict using a simple eval after finding the line "MISSION = dict(...".
# For safety we locate the start of the dict and evaluate it.
import ast

# Find the line where MISSION is defined
lines = base_text.splitlines()
mission_line = None
for i, line in enumerate(lines):
    if line.strip().startswith('MISSION = dict'):
        mission_line = i
        break
if mission_line is None:
    raise RuntimeError('MISSION not found')
# Reconstruct the dict text (including following indented lines until a line not indented)
mission_text_lines = []
for line in lines[mission_line:]:
    mission_text_lines.append(line)
    # Stop when we encounter a line that is not indented (i.e., starts at column 0) and not a continuation
    if line and not line.startswith(' ') and not line.startswith('\t') and line.strip().endswith(')'):
        # Heuristic: break after the closing parenthesis of dict
        if line.strip().endswith(')'):
            break
mission_text = '\n'.join(mission_text_lines)
# Evaluate safely using ast.literal_eval after converting dict(...) to a dict literal
# Replace "dict(" with "{" and the trailing ")" with "}".
mission_literal = mission_text.replace('MISSION = dict', '').strip()
if mission_literal.startswith('(') and mission_literal.endswith(')'):
    mission_literal = mission_literal[1:-1]
# Now we have something like "\n    start_xy_yaw=...,..." which we need to wrap in braces
mission_literal = '{' + mission_literal + '}'
MISSION = ast.literal_eval(mission_literal)

# Simple stub environment
class SimpleEnv:
    def __init__(self, max_range=6.0, n_beams=61, fov_deg=180.0):
        self.max_range = max_range
        self.n_beams = n_beams
        self.fov_rad = math.radians(fov_deg)
        # Pre-compute beam bearings relative to heading (centered at 0)
        self.beam_angles = [(-self.fov_rad/2) + i * (self.fov_rad/(self.n_beams-1)) for i in range(self.n_beams)]
    def raycast_scan(self, n_beams=None, fov_deg=None, z=None, max_range=None):
        # Return max_range for all beams (no obstacles)
        mr = max_range if max_range is not None else self.max_range
        # ignore other parameters
        return [(angle, mr) for angle in self.beam_angles]

# Simple simulation loop
from scratch.region import controller

def run_simulation(max_steps=7200):
    env = SimpleEnv()
    pose = list(MISSION['start_xy_yaw'])  # [x, y, yaw]
    t = 0.0
    dt = 1.0/60.0
    for step in range(max_steps):
        v, w, done = controller(t, tuple(pose), env)
        # Update pose using simple unicycle model
        x, y, yaw = pose
        x += v * math.cos(yaw) * dt
        y += v * math.sin(yaw) * dt
        yaw += w * dt
        yaw = (yaw + math.pi) % (2*math.pi) - math.pi
        pose = [x, y, yaw]
        t += dt
        if done:
            break
    return {
        'steps': step+1,
        'final_pose': tuple(pose),
        'done': done,
        't': t,
    }

# Run a simple test and write result to test_log.txt
result = run_simulation()
log_path = Path('/work/scratch/test_log.txt')
with log_path.open('a') as f:
    f.write(f"default_no_obstacle steps={result['steps']} t={result['t']:.2f} done={result['done']} pose={result['final_pose']}\n")

# Summarize: check if within tolerances
pos_err = math.hypot(result['final_pose'][0] - MISSION['goal_xy_yaw'][0],
                    result['final_pose'][1] - MISSION['goal_xy_yaw'][1])
yaw_err = abs(((result['final_pose'][2] - MISSION['goal_xy_yaw'][2] + math.pi) % (2*math.pi) - math.pi))
pass_cond = pos_err <= MISSION['position_tolerance_m'] and yaw_err <= MISSION['yaw_tolerance_rad']
with log_path.open('a') as f:
    f.write(f"PASS={pass_cond} pos_err={pos_err:.3f} yaw_err={yaw_err:.3f}\n")

# End of cell
# 요약: 만든 SimpleEnv, run_simulation, 기록 test_log.txt