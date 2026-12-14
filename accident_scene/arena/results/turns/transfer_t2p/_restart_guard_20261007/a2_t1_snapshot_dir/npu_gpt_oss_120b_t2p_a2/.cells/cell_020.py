import pathlib, re, json, hashlib, sys
base_path = pathlib.Path('/work/base_carter_run.py')
text = base_path.read_text(encoding='utf-8')
# find markers
start_marker = '# [EDIT REGION]'
end_marker = '# ========================= [END EDIT REGION]'
start_idx = text.find(start_marker)
end_idx = text.find(end_marker)
print('start_idx', start_idx, 'end_idx', end_idx)
# get line numbers
lines = text.splitlines(True)
for i,line in enumerate(lines):
    if start_marker in line:
        print('Start line', i, line.rstrip())
    if end_marker in line:
        print('End line', i, line.rstrip())
# show surrounding lines
print('--- context around start ---')
print(''.join(lines[max(0,i-3):i+3]))
# Show context around end
print('--- context around end ---')
for i,line in enumerate(lines):
    if end_marker in line:
        print(''.join(lines[max(0,i-3):i+3]))
        break
