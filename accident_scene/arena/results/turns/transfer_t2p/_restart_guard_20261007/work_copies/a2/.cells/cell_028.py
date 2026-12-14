import pathlib, json, sys
base_path = pathlib.Path('/work/base_carter_run.py')
lines = base_path.read_text(encoding='utf-8').splitlines()
for i, line in enumerate(lines, start=1):
    if '# [EDIT REGION]' in line:
        print('Edit start line', i, line)
    if '# ========================= [END EDIT REGION]' in line:
        print('Edit end line', i, line)
print('Total lines', len(lines))