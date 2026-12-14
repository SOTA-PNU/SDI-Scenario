import pathlib, ast, difflib, hashlib, sys, os

BASE_PATH = pathlib.Path('/work/base_carter_run.py')
REGION_PATH = pathlib.Path('/work/scratch/region.py')
OUT_PATH = pathlib.Path('/work/gpt_oss_120b_carter_run.py')
LOG_PATH = pathlib.Path('/work/scratch/test_log.txt')

START_MARKER = '# [EDIT REGION]'
END_MARKER = '# ========================= [END EDIT REGION]'

# Read base file
base_text = BASE_PATH.read_text(encoding='utf-8')
base_lines = base_text.splitlines(keepends=True)

# Find marker line indices
start_idx = None
end_idx = None
for i, line in enumerate(base_lines):
    if line.strip().startswith(START_MARKER):
        start_idx = i
    if line.strip().startswith(END_MARKER):
        end_idx = i
        break
if start_idx is None or end_idx is None:
    raise RuntimeError('Edit region markers not found')

# Read region code
region_code = REGION_PATH.read_text(encoding='utf-8')
region_lines = region_code.splitlines(keepends=True)

# Assemble new file: keep start marker line, then region code, then end marker line and rest
new_lines = []
# up to and including start marker line
new_lines.extend(base_lines[:start_idx+1])
# add region code (ensure it ends with newline)
if not region_lines[-1].endswith('\n'):
    region_lines[-1] = region_lines[-1] + '\n'
new_lines.extend(region_lines)
# add end marker line and everything after
new_lines.extend(base_lines[end_idx:])

new_text = ''.join(new_lines)
# Write candidate
OUT_PATH.write_text(new_text, encoding='utf-8')
print('Assembled candidate file at', OUT_PATH)

# Verification steps
# 1. Exactly one start and end marker
assert base_text.count(START_MARKER) == 1, 'Start marker count mismatch'
assert base_text.count(END_MARKER) == 1, 'End marker count mismatch'
# 2. Bytes before start and after end unchanged
base_bytes = BASE_PATH.read_bytes()
out_bytes = OUT_PATH.read_bytes()
# Compute byte positions of start and end markers in base
start_byte = base_text.encode('utf-8').find(START_MARKER.encode('utf-8'))
# Find newline after start marker line
start_line_end = base_text.find('\n', start_byte) + 1
end_byte = base_text.encode('utf-8').find(END_MARKER.encode('utf-8'))
# Ensure suffix after end marker unchanged (including marker line)
# The end marker line starts at end_byte, we compare from end_byte to end of file
assert base_bytes[end_byte:] == out_bytes[end_byte:], 'Suffix after end marker changed'
# 3. Compile
compile(new_text, str(OUT_PATH), 'exec')
# 4. AST import check (allow only math)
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
new_lines_check = new_text.splitlines(keepends=True)
diff = list(difflib.unified_diff(base_lines, new_lines_check, fromfile='base', tofile='candidate'))
changed = [line for line in diff if line.startswith('+') and not line.startswith('+++')]
print('Diff lines changed count:', len(changed))
# Log
with LOG_PATH.open('a') as f:
    f.write('Assemble: PASS\n')
    f.write(f'Diff changed lines: {len(changed)}\n')
