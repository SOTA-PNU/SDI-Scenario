import pathlib, textwrap, json, sys
base_path = pathlib.Path('/work/base_carter_run.py')
text = base_path.read_text(encoding='utf-8')
lines = text.splitlines()
for i, line in enumerate(lines):
    if '[EDIT REGION]' in line:
        print('Start marker line', i, repr(line))
    if '[END EDIT REGION]' in line:
        print('End marker line', i, repr(line))
