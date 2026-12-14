
import pathlib, hashlib, json, os, sys, math, textwrap

BASE_PATH = pathlib.Path('/work/base_carter_run.py')
CAND_PATH = pathlib.Path('/work/gpt_oss_120b_carter_run.py')
LOG_PATH = pathlib.Path('/work/scratch/test_log.txt')
FINAL_PATH = pathlib.Path('/work/scratch/final_check.txt')

# Compute SHA256 prefixes
base_bytes = BASE_PATH.read_bytes()
base_sha = hashlib.sha256(base_bytes).hexdigest()[:12]
cand_bytes = CAND_PATH.read_bytes()
cand_sha = hashlib.sha256(cand_bytes).hexdigest()[:12]

# Verify base SHA256 matches earlier recorded prefix (9046539a5ac2)
expected_base_prefix = '9046539a5ac2'
base_match = (base_sha == expected_base_prefix)

# Verify candidate file exists and its SHA256
candidate_exists = CAND_PATH.exists()

# Simple test harness
def simple_test():
    # import the controller from candidate file
    import importlib.util, types
    spec = importlib.util.spec_from_file_location('candidate', str(CAND_PATH))
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    ctrl = mod.controller
    # dummy env with raycast_scan returning empty list
    class DummyEnv:
        def raycast_scan(self, *args, **kwargs):
            # return empty list (no obstacles)
            return []
    env = DummyEnv()
    # initial pose from START
    START = mod.START
    GOAL = mod.GOAL
    pos_tol = mod.MISSION['position_tolerance_m']
    yaw_tol = mod.MISSION['yaw_tolerance_rad']
    x, y, yaw = START
    dt = 1.0/60.0
    max_steps = 5000  # enough steps (~83s)
    for step in range(max_steps):
        t = step * dt
        v, w, done = ctrl(t, (x, y, yaw), env)
        # update pose
        x += v * math.cos(yaw) * dt
        y += v * math.sin(yaw) * dt
        yaw += w * dt
        # wrap yaw
        while yaw <= -math.pi:
            yaw += 2*math.pi
        while yaw > math.pi:
            yaw -= 2*math.pi
        if done:
            # check final conditions
            dist = math.hypot(x - GOAL[0], y - GOAL[1])
            yaw_err = abs(((GOAL[2] - yaw + math.pi) % (2*math.pi)) - math.pi)
            return {
                'steps': step+1,
                'final_dist': dist,
                'final_yaw_err': yaw_err,
                'done': True,
                'within_pos_tol': dist <= pos_tol,
                'within_yaw_tol': yaw_err <= yaw_tol,
            }
    return {'steps': max_steps, 'done': False}

simple_result = simple_test()

# Write to test_log
with LOG_PATH.open('a') as f:
    f.write('SimpleTest: ' + json.dumps(simple_result) + '\n')

# Final check summary
summary_lines = []
summary_lines.append('Final check summary:')
summary_lines.append(f'Base SHA256 prefix: {base_sha} (expected {expected_base_prefix}) match={base_match}')
summary_lines.append(f'Candidate exists: {candidate_exists}, SHA256 prefix: {cand_sha}')
summary_lines.append(f'SimpleTest result: {simple_result}')
summary_lines.append('Candidate vs Base diff lines count:')
# compute diff line count
import difflib
base_text = BASE_PATH.read_text(encoding='utf-8')
cand_text = CAND_PATH.read_text(encoding='utf-8')
base_lines = base_text.splitlines(keepends=True)
cand_lines = cand_text.splitlines(keepends=True)
diff = list(difflib.unified_diff(base_lines, cand_lines, fromfile='base', tofile='candidate'))
changed = [line for line in diff if line.startswith('+') and not line.startswith('+++')]
summary_lines.append(str(len(changed)))
# Write final_check.txt
FINAL_PATH.write_text('\n'.join(summary_lines), encoding='utf-8')
print('Wrote final_check.txt')
print('\n'.join(summary_lines))
