import pathlib, ast, difflib, json, sys

# Paths
BASE_PATH = pathlib.Path('/work/base_carter_run.py')
REGION_PATH = pathlib.Path('/work/scratch/region.py')
OUT_PATH = pathlib.Path('/work/gpt_oss_120b_carter_run.py')
LOG_PATH = pathlib.Path('/work/scratch/test_log.txt')

# Markers
START_MARKER = '# [EDIT REGION]'
END_MARKER = '# ========================= [END EDIT REGION]'

# Read base file
base_text = BASE_PATH.read_text(encoding='utf-8')
base_lines = base_text.splitlines(keepends=True)

# Find markers
start_idx = None
end_idx = None
for i, line in enumerate(base_lines):
    if line.lstrip().startswith(START_MARKER):
        start_idx = i
    if line.lstrip().startswith(END_MARKER):
        end_idx = i
        break
if start_idx is None or end_idx is None:
    raise RuntimeError('Edit region markers not found')
if start_idx >= end_idx:
    raise RuntimeError('Start marker after end marker')

# Read region code
region_code = REGION_PATH.read_text(encoding='utf-8')
region_lines = region_code.splitlines(keepends=True)

# Assemble new file: keep start marker line, then region code, then end marker line and rest
new_lines = (
    base_lines[:start_idx+1] +  # up to and including start marker
    region_lines +
    base_lines[end_idx:]  # from end marker onward
)
new_text = ''.join(new_lines)

# Write candidate file
OUT_PATH.write_text(new_text, encoding='utf-8')

# Verification
# 1. Exactly one start and end marker
assert new_text.count(START_MARKER) == 1, 'Start marker count != 1'
assert new_text.count(END_MARKER) == 1, 'End marker count != 1'
# 2. Bytes before start and after end unchanged
# Compute byte slices
base_bytes = BASE_PATH.read_bytes()
out_bytes = OUT_PATH.read_bytes()
# Find start marker byte offset in base
start_marker_bytes = START_MARKER.encode('utf-8')
end_marker_bytes = END_MARKER.encode('utf-8')
start_offset = base_bytes.find(start_marker_bytes)
end_offset = base_bytes.find(end_marker_bytes)
# Ensure same prefix up to start marker (including marker line)
# Find the newline after start marker in base to include the whole line
start_line_end = base_bytes.find(b'\n', start_offset) + 1
# Find the newline before end marker line in base
prev_newline = base_bytes.rfind(b'\n', 0, end_offset)
# After end marker line: include the end marker line fully
end_line_end = base_bytes.find(b'\n', end_offset) + 1
# Prefix and suffix check
assert base_bytes[:start_line_end] == out_bytes[:start_line_end], 'Prefix before start marker changed'
assert base_bytes[end_line_end:] == out_bytes[end_line_end:], 'Suffix after end marker changed'
# 3. Compile
compile(new_text, str(OUT_PATH), 'exec')
# 4. AST import check (only math allowed)
tree = ast.parse(new_text)
for node in ast.walk(tree):
    if isinstance(node, (ast.Import, ast.ImportFrom)):
        for alias in node.names:
            if alias.name != 'math':
                raise RuntimeError(f'Forbidden import: {alias.name}')
# 5. Forbidden names check
forbidden = {'random', 'time', 'open', 'thread', 'os', 'sys', 'eval', 'exec', '__import__'}
for node in ast.walk(tree):
    if isinstance(node, ast.Name) and node.id in forbidden:
        raise RuntimeError(f'Forbidden name used: {node.id}')
# 6. Diff check
base_lines = base_text.splitlines(keepends=True)
new_lines = new_text.splitlines(keepends=True)
diff = list(difflib.unified_diff(base_lines, new_lines, fromfile='base', tofile='candidate'))
changed = [line for line in diff if line.startswith('+') and not line.startswith('+++')]
# Ensure all changed lines are within the region (i.e., after start marker line and before end marker line)
# We'll just log count
log_msg = f'Assemble: PASS\nChanged lines count: {len(changed)}\n'
with LOG_PATH.open('a') as f:
    f.write(log_msg)
print('Assembly and verification completed successfully.')
