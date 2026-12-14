import pathlib, os, hashlib, ast, sys, time

# Step 1: edit region.py to remove import statements
region_path = pathlib.Path('/work/scratch/region.py')
region_text = region_path.read_text()
# Remove any lines that start with 'import' or 'from'
new_lines = []
for line in region_text.splitlines():
    stripped = line.strip()
    if stripped.startswith('import ') or stripped.startswith('from '):
        # skip this line
        continue
    new_lines.append(line)
new_region_text = '\n'.join(new_lines) + '\n'
region_path.write_text(new_region_text)
print('Edited region.py, removed import statements')

# Step 2: run assemble.py to produce candidate file
assemble_path = pathlib.Path('/work/scratch/assemble.py')
output_path = pathlib.Path('/work/gpt_oss_120b_carter_run.py')
# Run assemble via subprocess
import subprocess, shlex
result = subprocess.run([sys.executable, str(assemble_path), str(output_path)], capture_output=True, text=True)
print('Assemble stdout:', result.stdout)
print('Assemble stderr:', result.stderr)
print('Return code:', result.returncode)

# Step 3: create a simple mock environment and run a basic test
# Define mock env with raycast_scan returning empty list
class MockEnv:
    def raycast_scan(self, *args, **kwargs):
        # Return empty scan (no obstacles)
        return []

# Load the assembled controller module
module_code = output_path.read_text()
module_globals = {}
exec(module_code, module_globals)
controller = module_globals.get('controller')
if controller is None:
    raise RuntimeError('controller not found after assembly')

# Simulate simple motion from START to GOAL
# Use the START and GOAL from the assembled file (they are defined in globals)
START = module_globals['START']
GOAL = module_globals['GOAL']
# Simple simulation parameters
pos = list(START[:2])
yaw = START[2]
# simulation loop
max_steps = 10000
dt = 1.0/60.0
env = MockEnv()
success = False
for step in range(max_steps):
    t = step * dt
    v, w, done = controller(t, (pos[0], pos[1], yaw), env)
    # integrate pose
    yaw += w * dt
    pos[0] += v * math.cos(yaw) * dt
    pos[1] += v * math.sin(yaw) * dt
    if done:
        # check tolerance
        dist = math.hypot(pos[0] - GOAL[0], pos[1] - GOAL[1])
        yaw_err = abs(((GOAL[2] - yaw + math.pi) % (2*math.pi)) - math.pi)
        if dist <= module_globals['MISSION']['position_tolerance_m'] and yaw_err <= module_globals['MISSION']['yaw_tolerance_rad']:
            success = True
        break
    if t > module_globals['MISSION']['timeout_s']:
        break

# Write test log
log_path = pathlib.Path('/work/scratch/test_log.txt')
log_entry = f"{time.time():.0f} SIMPLE_TEST {'PASS' if success else 'FAIL'}\n"
log_path.write_text(log_entry)
print('Test log written, success:', success)

# Step 4: final check file creation
final_check_path = pathlib.Path('/work/scratch/final_check.txt')
# Verify that assembled file matches base except region
base_bytes = pathlib.Path('/work/base_carter_run.py').read_bytes()
region_bytes = pathlib.Path('/work/scratch/region.py').read_bytes()
# Reassemble manually to compare
start_marker = b'# [EDIT REGION]'
end_marker = b'# ========================= [END EDIT REGION]'
start_idx = base_bytes.find(start_marker)
start_line_end = base_bytes.find(b'\n', start_idx) + 1
end_idx = base_bytes.find(end_marker)
end_line_start = base_bytes.rfind(b'\n', 0, end_idx) + 1
reassembled = base_bytes[:start_line_end] + region_bytes + base_bytes[end_line_start:]
# Compare to candidate file bytes
candidate_bytes = output_path.read_bytes()
check_pass = reassembled == candidate_bytes
final_check_path.write_text(f'Assembly check: {"PASS" if check_pass else "FAIL"}\n')
print('Final check written, assembly match:', check_pass)
