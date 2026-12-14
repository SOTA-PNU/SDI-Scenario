
import pathlib, hashlib, ast, difflib, sys, re

BASE_PATH = pathlib.Path('/work/base_carter_run.py')
REGION_PATH = pathlib.Path('/work/scratch/region.py')
OUT_PATH = pathlib.Path('/work/gpt_oss_120b_carter_run.py')
LOG_PATH = pathlib.Path('/work/scratch/test_log.txt')

# Markers
START_MARKER = '# [EDIT REGION]'
END_MARKER = '# ========================= [END EDIT REGION]'

base_text = BASE_PATH.read_text(encoding='utf-8')
# Find markers
start_idx = base_text.find(START_MARKER)
end_idx = base_text.find(END_MARKER)
if start_idx == -1 or end_idx == -1:
    raise RuntimeError('Edit region markers not found')
# Determine line boundaries
start_line_end = base_text.find('
', start_idx) + 1
end_line_start = base_text.rfind('
', 0, end_idx) + 1
# Read region code
region_code = REGION_PATH.read_text(encoding='utf-8')
# Build new file content
new_text = base_text[:start_line_end] + region_code + '
' + base_text[end_line_start:]
# Write candidate
OUT_PATH.write_text(new_text, encoding='utf-8')
print('Assembled candidate file at', OUT_PATH)

# Verify
# 1. Exactly one start and end marker
assert base_text.count(START_MARKER) == 1
assert base_text.count(END_MARKER) == 1
# 2. Bytes before start and after end unchanged
base_bytes = BASE_PATH.read_bytes()
out_bytes = OUT_PATH.read_bytes()
assert base_bytes[:start_idx] == out_bytes[:start_idx]
assert base_bytes[end_idx:] == out_bytes[end_idx + len(END_MARKER):]
# 3. Compile
compile(new_text, str(OUT_PATH), 'exec')
# 4. AST import check (only allow math)
 tree = ast.parse(new_text)
for node in ast.walk(tree):
    if isinstance(node, (ast.Import, ast.ImportFrom)):
        for alias in node.names:
            if alias.name != 'math':
                raise RuntimeError('Forbidden import found: ' + alias.name)
# 5. Forbidden names
forbidden = {'random', 'time', 'open', 'thread', 'os', 'sys', 'eval', 'exec', '__import__'}
for node in ast.walk(tree):
    if isinstance(node, ast.Name) and node.id in forbidden:
        raise RuntimeError('Forbidden name used: ' + node.id)
# 6. Diff check
base_lines = base_text.splitlines(keepends=True)
new_lines = new_text.splitlines(keepends=True)
 diff = list(difflib.unified_diff(base_lines, new_lines, fromfile='base', tofile='candidate'))
changed = [line for line in diff if line.startswith('+') and not line.startswith('+++')]
print('Diff lines changed count:', len(changed))
# Write diff summary to test_log
with LOG_PATH.open('a') as f:
    f.write('Assemble: PASS
')
    f.write(f'Diff changed lines: {len(changed)}
')
