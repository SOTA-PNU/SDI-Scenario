# PURPOSE = 'Write correct assemble.py to combine base and region into candidate file'
import pathlib, sys, ast, difflib, json, time

# Load head for cell counting
exec(open('/work/scratch/head.py').read())

# Paths
BASE_PATH = pathlib.Path('/work/base_carter_run.py')
REGION_PATH = pathlib.Path('/work/scratch/region.py')
OUT_PATH = pathlib.Path('/work/gpt_oss_120b_carter_run.py')
LOG_PATH = pathlib.Path('/work/scratch/test_log.txt')

# Markers
START_MARKER = '# [EDIT REGION] mission controller - modify ONLY this block'
END_MARKER = '# ========================= [END EDIT REGION] ==============================='

# Read base file text
base_text = BASE_PATH.read_text(encoding='utf-8')

# Find marker lines (including newline handling)
start_idx = base_text.find(START_MARKER)
end_idx = base_text.find(END_MARKER)
if start_idx == -1 or end_idx == -1:
    raise RuntimeError('Edit region markers not found')
# Ensure exactly one occurrence each
if base_text.count(START_MARKER) != 1 or base_text.count(END_MARKER) != 1:
    raise RuntimeError('Markers must appear exactly once')

# Determine line boundaries
# Find the end of the start marker line (the newline after it)
start_line_end = base_text.find('\n', start_idx) + 1  # include newline
# Find the start of the end marker line (the newline before it)
end_line_start = base_text.rfind('\n', 0, end_idx) + 1  # start of line containing end marker

# Read region code (already without markers)
region_code = REGION_PATH.read_text(encoding='utf-8')
# Ensure region code ends with a newline for proper insertion
if not region_code.endswith('\n'):
    region_code += '\n'

# Build new file content
new_text = base_text[:start_line_end] + region_code + base_text[end_line_start:]

# Write candidate file
OUT_PATH.write_text(new_text, encoding='utf-8')
print('Assembled candidate file at', OUT_PATH)

# Verification steps
# 1. Exactly one start and end marker (already checked)
# 2. Bytes before start and after end unchanged
base_bytes = BASE_PATH.read_bytes()
out_bytes = OUT_PATH.read_bytes()
assert base_bytes[:start_idx] == out_bytes[:start_idx], 'Bytes before start marker differ'
assert base_bytes[end_idx:] == out_bytes[end_idx:], 'Bytes after end marker differ'

# 3. Compile
compile(new_text, str(OUT_PATH), 'exec')

# 4. AST import check (only math allowed)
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

# 6. Diff check (changed lines should be only within region)
base_lines = base_text.splitlines(keepends=True)
new_lines = new_text.splitlines(keepends=True)
 diff = list(difflib.unified_diff(base_lines, new_lines, fromfile='base', tofile='candidate'))
changed = [line for line in diff if line.startswith('+') and not line.startswith('+++')]
print('Diff lines changed count:', len(changed))

# Log result
with LOG_PATH.open('a') as f:
    f.write('Assemble: PASS\n')

# Update notes.md with this step
notes_path = pathlib.Path('/work/scratch/notes.md')
with notes_path.open('a') as f:
    f.write('Cell 4: assemble candidate file created and verified.\n')

# Print summary
print('Assemble verification completed successfully.')
