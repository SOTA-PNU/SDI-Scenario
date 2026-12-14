import pathlib, hashlib, ast, difflib, sys, re

BASE_PATH = pathlib.Path('/work/base_carter_run.py')
REGION_PATH = pathlib.Path('/work/scratch/region.py')
OUT_PATH = pathlib.Path('/work/gpt_oss_120b_carter_run.py')
LOG_PATH = pathlib.Path('/work/scratch/test_log.txt')

START_MARKER = '# [EDIT REGION]'
END_MARKER = '# ========================= [END EDIT REGION]'

base_text = BASE_PATH.read_text(encoding='utf-8')

# Find markers
start_idx = base_text.find(START_MARKER)
end_idx = base_text.find(END_MARKER)
if start_idx == -1 or end_idx == -1:
    raise RuntimeError('Edit region markers not found')
# Determine line boundaries
# Find end of line after start marker
start_line_end = base_text.find('\n', start_idx) + 1
# Find start of line containing end marker
end_line_start = base_text.rfind('\n', 0, end_idx) + 1
# Read region code
region_code = REGION_PATH.read_text(encoding='utf-8')
# Build new file content
new_text = base_text[:start_line_end] + region_code + '\n' + base_text[end_line_start:]
# Write candidate
OUT_PATH.write_text(new_text, encoding='utf-8')
print('Assembled candidate file at', OUT_PATH)

# Verify
assert base_text.count(START_MARKER) == 1
assert base_text.count(END_MARKER) == 1
# Ensure unchanged bytes before start and after end
base_bytes = BASE_PATH.read_bytes()
out_bytes = OUT_PATH.read_bytes()
assert base_bytes[:start_idx] == out_bytes[:start_idx]
# For suffix, we need to compare from end_line_start onward (including end marker line) maybe? Let's compare after end_line_start+len(end marker line)
# Compute length of end marker line in base
end_line_end = base_text.find('\n', end_idx) + 1
assert base_bytes[end_line_end:] == out_bytes[end_line_end:]
# Compile
compile(new_text, str(OUT_PATH), 'exec')
# AST import check (only allow math)
import ast
tree = ast.parse(new_text)
for node in ast.walk(tree):
    if isinstance(node, (ast.Import, ast.ImportFrom)):
        for alias in node.names:
            if alias.name != 'math':
                raise RuntimeError('Forbidden import found: ' + alias.name)
# Forbidden names
forbidden = {'random', 'time', 'open', 'thread', 'os', 'sys', 'eval', 'exec', '__import__'}
for node in ast.walk(tree):
    if isinstance(node, ast.Name) and node.id in forbidden:
        raise RuntimeError('Forbidden name used: ' + node.id)
# Diff check
base_lines = base_text.splitlines(keepends=True)
new_lines = new_text.splitlines(keepends=True)
 diff = list(difflib.unified_diff(base_lines, new_lines, fromfile='base', tofile='candidate'))
changed = [line for line in diff if line.startswith('+') and not line.startswith('+++')]
print('Diff lines changed count:', len(changed))
# Write diff summary to test_log
with LOG_PATH.open('a') as f:
    f.write('Assemble: PASS\n')
    f.write(f'Diff changed lines: {len(changed)}\n')
