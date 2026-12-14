import pathlib, hashlib, ast, difflib, sys, json

BASE_PATH = pathlib.Path('/work/base_carter_run.py')
REGION_PATH = pathlib.Path('/work/scratch/region.py')
OUT_PATH = pathlib.Path('/work/gpt_oss_120b_carter_run.py')
LOG_PATH = pathlib.Path('/work/scratch/test_log.txt')
FINAL_CHECK_PATH = pathlib.Path('/work/scratch/final_check.txt')

START_MARKER = '# [EDIT REGION] mission controller - modify ONLY this block'
END_MARKER = '# ========================= [END EDIT REGION] ==============================='

# Read base file
base_text = BASE_PATH.read_text(encoding='utf-8')
# Find markers
start_idx = base_text.find(START_MARKER)
end_idx = base_text.find(END_MARKER)
if start_idx == -1 or end_idx == -1:
    raise RuntimeError('Edit region markers not found')
# Ensure only one occurrence each
if base_text.count(START_MARKER) != 1 or base_text.count(END_MARKER) != 1:
    raise RuntimeError('Markers appear multiple times')
# Determine line boundaries
# start_line_end: position after newline following the start marker line
start_line_end = base_text.find('\n', start_idx) + 1  # include newline
# end_line_start: start index of line containing end marker (including its line start)
# Find the newline before end marker line
prev_nl = base_text.rfind('\n', 0, end_idx)
if prev_nl == -1:
    # end marker is on first line (unlikely)
    end_line_start = 0
else:
    end_line_start = prev_nl + 1
# Read region code
region_code = REGION_PATH.read_text(encoding='utf-8')
# Ensure region code ends without extra newline (we'll add one)
region_code = region_code.rstrip('\n')
# Build new file content
new_text = base_text[:start_line_end] + region_code + '\n' + base_text[end_line_start:]
# Write candidate
OUT_PATH.write_text(new_text, encoding='utf-8')
print('Assembled candidate file at', OUT_PATH)

# Verification steps
# 1. Exactly one start and end marker
assert base_text.count(START_MARKER) == 1, 'Start marker count != 1'
assert base_text.count(END_MARKER) == 1, 'End marker count != 1'
# 2. Bytes before start marker (including it) unchanged, and after end marker unchanged
base_bytes = BASE_PATH.read_bytes()
out_bytes = OUT_PATH.read_bytes()
# prefix up to start_line_end
prefix_len = start_line_end
assert base_bytes[:prefix_len] == out_bytes[:prefix_len], 'Prefix before start marker changed'
# suffix from end_line_start (including end marker line) to end
assert base_bytes[end_line_start:] == out_bytes[end_line_start:], 'Suffix after end marker changed'
# 3. Compile
compile(new_text, str(OUT_PATH), 'exec')
# 4. AST import check (only allow math)
tree = ast.parse(new_text)
for node in ast.walk(tree):
    if isinstance(node, (ast.Import, ast.ImportFrom)):
        for alias in node.names:
            if alias.name != 'math':
                raise RuntimeError('Forbidden import found: ' + alias.name)
# 5. Forbidden names check
forbidden = {'random', 'time', 'open', 'thread', 'os', 'sys', 'eval', 'exec', '__import__'}
for node in ast.walk(tree):
    if isinstance(node, ast.Name) and node.id in forbidden:
        raise RuntimeError('Forbidden name used: ' + node.id)
# 6. Diff check
base_lines = base_text.splitlines(keepends=True)
new_lines = new_text.splitlines(keepends=True)
# Compute unified diff
diff = list(difflib.unified_diff(base_lines, new_lines, fromfile='base', tofile='candidate'))
# Count changed lines (lines starting with '+' but not file headers)
changed = [line for line in diff if line.startswith('+') and not line.startswith('+++')]
changed_count = len(changed)
print('Diff changed lines count:', changed_count)
# Write diff summary to test_log
with LOG_PATH.open('a', encoding='utf-8') as f:
    f.write('Assemble: PASS\n')
    f.write(f'Diff changed lines: {changed_count}\n')

# Final check: write summary
sha256 = hashlib.sha256(OUT_PATH.read_bytes()).hexdigest()
summary = {
    'assembly': 'PASS',
    'sha256_prefix': sha256[:12],
    'diff_changed_lines': changed_count,
    'notes': 'Candidate assembled and passed static checks.'
}
FINAL_CHECK_PATH.write_text(json.dumps(summary, indent=2), encoding='utf-8')
print('Final check written to', FINAL_CHECK_PATH)

# Additional simple runtime test: import candidate and call controller with dummy env
# Define dummy env
class DummyEnv:
    def raycast_scan(self, *args, **kwargs):
        # Return empty list (no obstacles)
        return []

dummy_env = DummyEnv()
# Import candidate as module
import importlib.util, types
spec = importlib.util.spec_from_file_location('candidate_mod', str(OUT_PATH))
candidate_mod = importlib.util.module_from_spec(spec)
sys.modules['candidate_mod'] = candidate_mod
spec.loader.exec_module(candidate_mod)
# Get controller
ctrl = getattr(candidate_mod, 'controller', None)
if ctrl is None:
    raise RuntimeError('controller not found in candidate')
# Call controller with start pose
start_pose = candidate_mod.START
v, w, done = ctrl(0.0, start_pose, dummy_env)
print('Runtime test controller output:', v, w, done)

# Record runtime test result
with LOG_PATH.open('a', encoding='utf-8') as f:
    f.write(f'Runtime test: v={v}, w={w}, done={done}\n')
