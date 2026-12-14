# PURPOSE = 'Create assemble script'
exec(open('/work/scratch/head.py').read())
import pathlib, re, json, sys, hashlib

BASE_PATH = pathlib.Path('base_carter_run.py')
REGION_PATH = pathlib.Path('scratch/region.py')
OUTPUT_PATH = pathlib.Path('scratch/candidate.py')

# Read base file
base_text = BASE_PATH.read_text()
# Find markers
start_marker = '# [EDIT REGION]'
end_marker = '# ========================= [END EDIT REGION]'
start_idx = base_text.find(start_marker)
end_idx = base_text.find(end_marker)
if start_idx == -1 or end_idx == -1:
    raise RuntimeError('Edit markers not found')
# Ensure markers appear exactly once
if base_text.count(start_marker) != 1 or base_text.count(end_marker) != 1:
    raise RuntimeError('Markers must appear exactly once')
# Compute positions
start_line_end = base_text.find('\n', start_idx) + 1  # include newline after start marker line
end_line_start = base_text.rfind('\n', 0, end_idx) + 1  # start of end marker line
# Assemble new content
region_text = REGION_PATH.read_text()
new_text = base_text[:start_line_end] + region_text + '\n' + base_text[end_line_start:]
# Write candidate
OUTPUT_PATH.write_text(new_text)

# Verification steps
# 1. Check markers count again in output
out_text = OUTPUT_PATH.read_text()
assert out_text.count(start_marker) == 1, 'Start marker count mismatch'
assert out_text.count(end_marker) == 1, 'End marker count mismatch'
# 2. Ensure surrounding parts unchanged (bytes before start and after end)
assert out_text[:start_line_end] == base_text[:start_line_end], 'Pre-marker bytes differ'
assert out_text[end_line_start:] == base_text[end_line_start:], 'Post-marker bytes differ'
# 3. Compile
compile(out_text, OUTPUT_PATH.name, 'exec')
# 4. AST checks for imports and prohibited names
import ast
tree = ast.parse(out_text)
# Find import statements
imports = [node for node in ast.walk(tree) if isinstance(node, (ast.Import, ast.ImportFrom))]
if imports:
    raise RuntimeError('Import statements found in edited region')
# Prohibited names
prohibited = {'random', 'time', 'open', 'thread', 'os', 'sys', 'eval', 'exec', '__import__'}
found = set()
for node in ast.walk(tree):
    if isinstance(node, ast.Name) and node.id in prohibited:
        found.add(node.id)
if found:
    raise RuntimeError(f'Prohibited names used: {found}')

# Write verification result to test_log.txt
log_path = pathlib.Path('scratch/test_log.txt')
log_path.parent.mkdir(parents=True, exist_ok=True)
log_path.write_text('Assembly verification PASS\n')

# Write final check summary
final_path = pathlib.Path('scratch/final_check.txt')
final_path.write_text('Assembly and static checks PASS')

# Create submission file (copy of candidate as per system spec)
submission_path = pathlib.Path('gpt_oss_120b_carter_run.py')
submission_path.write_text(new_text)

print('Assemble and verification completed')
