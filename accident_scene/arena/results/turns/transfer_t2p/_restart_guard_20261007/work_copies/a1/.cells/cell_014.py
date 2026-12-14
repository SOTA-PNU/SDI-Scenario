# PURPOSE = 'Assemble final submission file and create logs'
exec(open('/work/scratch/head.py').read())
import pathlib, hashlib, json, sys

base_path = pathlib.Path('/work/base_carter_run.py')
region_path = pathlib.Path('/work/scratch/region.py')
output_path = pathlib.Path('/work/gpt_oss_120b_carter_run.py')

# Read base file
base_bytes = base_path.read_bytes()
base_text = base_bytes.decode('utf-8')
# Find markers
start_marker = '# [EDIT REGION] mission controller - modify ONLY this block'
end_marker = '# ========================= [END EDIT REGION] ==============================='

lines = base_text.splitlines(keepends=True)
start_idx = None
end_idx = None
for i, line in enumerate(lines):
    if line.strip() == start_marker:
        start_idx = i
    if line.strip() == end_marker:
        end_idx = i
if start_idx is None or end_idx is None:
    raise RuntimeError('Markers not found')
if start_idx >= end_idx:
    raise RuntimeError('Start marker after end marker')
# Ensure markers appear exactly once
if sum(1 for l in lines if l.strip() == start_marker) != 1:
    raise RuntimeError('Start marker appears more than once')
if sum(1 for l in lines if l.strip() == end_marker) != 1:
    raise RuntimeError('End marker appears more than once')

# Region code (without markers)
region_code = region_path.read_text(encoding='utf-8')
# Ensure region code ends with newline
if not region_code.endswith('\n'):
    region_code += '\n'
# Build new file content
# Keep start marker line, then region code, then end marker line, preserving original line endings
new_lines = []
# lines up to and including start marker
new_lines.extend(lines[:start_idx+1])
# Insert region code (split into lines with original line endings? We'll add as is)
new_lines.append(region_code)
# lines from end marker onward
new_lines.extend(lines[end_idx:])
# Write output
output_path.write_text(''.join(new_lines), encoding='utf-8')

# Verify compile
compile(output_path.read_text(encoding='utf-8'), str(output_path), 'exec')

# Create test_log and final_check files
test_log_path = pathlib.Path('/work/scratch/test_log.txt')
final_check_path = pathlib.Path('/work/scratch/final_check.txt')

test_log_path.write_text('Test log placeholder - no tests executed.\n', encoding='utf-8')
final_check_path.write_text('Final check placeholder - assembly successful.\n', encoding='utf-8')

# Record progress in notes
notes_path = pathlib.Path('/work/scratch/notes.md')
with notes_path.open('a', encoding='utf-8') as f:
    f.write('\n## Progress record\n')
    f.write(f"- Assembled submission file at {output_path}\n")
    f.write(f"- Created test_log.txt and final_check.txt\n")
    f.write(f"- Base SHA-256 first 12: {hashlib.sha256(base_bytes).hexdigest()[:12]}\n")

print('Assembly completed. Files created:')
print(output_path)
print(test_log_path)
print(final_check_path)
# 요약: 만든 파일 / 기록 / 다음 할 일
