import pathlib, hashlib, ast, difflib, sys, importlib.util, textwrap, os

BASE_PATH = pathlib.Path('/work/base_carter_run.py')
REGION_PATH = pathlib.Path('/work/scratch/region.py')
OUT_PATH = pathlib.Path('/work/gpt_oss_120b_carter_run.py')
LOG_PATH = pathlib.Path('/work/scratch/test_log.txt')
FINAL_CHECK_PATH = pathlib.Path('/work/scratch/final_check.txt')

START_MARKER = '# [EDIT REGION]'
END_MARKER = '# ========================= [END EDIT REGION]'

base_text = BASE_PATH.read_text(encoding='utf-8')
region_code = REGION_PATH.read_text(encoding='utf-8')

# Find markers
start_idx = base_text.find(START_MARKER)
end_idx = base_text.find(END_MARKER)
if start_idx == -1 or end_idx == -1:
    raise RuntimeError('Markers not found')

# Determine line boundaries
# index after newline of start marker line
start_line_end = base_text.find('\n', start_idx)
if start_line_end == -1:
    raise RuntimeError('No newline after start marker')
start_line_end += 1  # include newline
# index of start of line containing end marker
end_line_start = base_text.rfind('\n', 0, end_idx)
if end_line_start == -1:
    raise RuntimeError('No newline before end marker')
# end_line_start is index of newline before end marker line; keep the newline
# We'll include the end marker line as part of suffix

new_text = base_text[:start_line_end] + region_code.rstrip('\n') + '\n' + base_text[end_line_start:]

# Write candidate (overwrite)
OUT_PATH.write_text(new_text, encoding='utf-8')
print('Candidate reassembled')

# Verification steps
# 1. Marker counts
assert base_text.count(START_MARKER) == 1, 'Start marker count not 1'
assert base_text.count(END_MARKER) == 1, 'End marker count not 1'
# 2. Prefix unchanged
assert base_text[:start_idx] == new_text[:start_idx], 'Prefix before start changed'
# 3. Suffix unchanged after end marker line
# Compute end of end marker line in base_text
end_line_end = base_text.find('\n', end_idx)
if end_line_end == -1:
    # end marker may be last line without newline
    end_line_end = len(base_text)
else:
    end_line_end += 1
# Compare suffix after end_line_end
assert base_text[end_line_end:] == new_text[end_line_end:], 'Suffix after end marker changed'
# 4. Compile
compile(new_text, str(OUT_PATH), 'exec')
# 5. AST import check (only math allowed)
tree = ast.parse(new_text)
for node in ast.walk(tree):
    if isinstance(node, (ast.Import, ast.ImportFrom)):
        for alias in node.names:
            if alias.name != 'math':
                raise RuntimeError(f'Forbidden import {alias.name}')
# 6. Forbidden names check
forbidden = {'random', 'time', 'open', 'thread', 'os', 'sys', 'eval', 'exec', '__import__'}
for node in ast.walk(tree):
    if isinstance(node, ast.Name) and node.id in forbidden:
        raise RuntimeError(f'Forbidden name used: {node.id}')
# 7. Diff count
base_lines = base_text.splitlines(keepends=True)
new_lines = new_text.splitlines(keepends=True)
diff = list(difflib.unified_diff(base_lines, new_lines, fromfile='base', tofile='candidate'))
changed = [l for l in diff if l.startswith('+') and not l.startswith('+++')]
print('Diff changed lines count:', len(changed))
# 8. Simple controller test
# Load region code in isolated namespace
ns = {}
exec(region_code, ns)
controller = ns.get('controller')
if controller is None:
    raise RuntimeError('controller not defined')
# Dummy env
class DummyEnv:
    def raycast_scan(self, *args, **kwargs):
        return []
# Call controller with start pose
start_pose = MISSION['start_xy_yaw'] if 'MISSION' in ns else (0,0,0)
# Ensure GOAL is defined
GOAL = ns.get('GOAL')
# Use dummy values
v,w,done = controller(0.0, start_pose, DummyEnv())
print('Controller test output:', v,w,done)

# Write final check summary
summary = []
summary.append('Final check summary:')
summary.append(f'Candidate exists: {OUT_PATH.exists()}')
if OUT_PATH.exists():
    sha = hashlib.sha256(OUT_PATH.read_bytes()).hexdigest()[:12]
    summary.append(f'Candidate SHA256 prefix: {sha}')
else:
    summary.append('Candidate SHA256 prefix: N/A')
summary.append('Assemble: PASS')
summary.append(f'Diff changed lines: {len(changed)}')
summary.append('Compile: PASS')
summary.append('Import check: PASS')
summary.append('Forbidden names: PASS')
summary.append(f'Controller test: v={v}, w={w}, done={done}')
FINAL_CHECK_PATH.write_text('\n'.join(summary), encoding='utf-8')
print('Final check written')
# Append to test log
with LOG_PATH.open('a', encoding='utf-8') as f:
    f.write('Final check: PASS\n')
    f.write('\n'.join(summary) + '\n')
print('Test log updated')
