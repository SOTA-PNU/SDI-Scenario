PURPOSE = 'check timestamps and final verification'
exec(open('/work/scratch/head.py').read())
import os, pathlib, hashlib, time
# Paths
test_log = pathlib.Path('/work/scratch/test_log.txt')
final_check = pathlib.Path('/work/scratch/final_check.txt')
candidate = pathlib.Path('/work/gpt_oss_120b_carter_run.py')
# Get modification times
def fmt_mtime(p):
    if p.exists():
        return time.strftime('%Y-%m-%d %H:%M:%S', time.localtime(p.stat().st_mtime))
    else:
        return 'MISSING'
print('test_log mtime:', fmt_mtime(test_log))
print('final_check mtime:', fmt_mtime(final_check))
print('candidate mtime:', fmt_mtime(candidate))
# Verify candidate exists and compute sha256 prefix
if candidate.exists():
    import hashlib
    data = candidate.read_bytes()
    sha = hashlib.sha256(data).hexdigest()[:12]
    print('candidate sha256 prefix:', sha)
else:
    print('candidate missing')
# Reassemble manually to verify match
base_bytes = pathlib.Path('/work/base_carter_run.py').read_bytes()
region_bytes = pathlib.Path('/work/scratch/region.py').read_bytes()
start_marker = b'# [EDIT REGION]'
end_marker = b'# ========================= [END EDIT REGION]'
start_idx = base_bytes.find(start_marker)
start_line_end = base_bytes.find(b'\n', start_idx) + 1
end_idx = base_bytes.find(end_marker)
end_line_start = base_bytes.rfind(b'\n', 0, end_idx) + 1
reassembled = base_bytes[:start_line_end] + region_bytes + base_bytes[end_line_start:]
# Compare
match = reassembled == candidate.read_bytes()
print('assembly match:', match)
# Check that controller function exists in region
import ast
region_ast = ast.parse(region_bytes)
has_controller = any(isinstance(node, ast.FunctionDef) and node.name == 'controller' for node in region_ast.body)
print('controller exists in region:', has_controller)
# Check prohibited imports/names
prohibited = {'random', 'time', 'open', 'thread', 'os', 'sys', 'eval', 'exec', '__import__'}
bad_names = set()
for node in ast.walk(region_ast):
    if isinstance(node, ast.Name) and node.id in prohibited:
        bad_names.add(node.id)
print('prohibited names used:', bad_names)
# Write final check again (overwrite) with verification result
final_check.write_text(f'Assembly match: {match}\nController present: {has_controller}\nProhibited names: {bad_names}\n')
print('Final check file updated')