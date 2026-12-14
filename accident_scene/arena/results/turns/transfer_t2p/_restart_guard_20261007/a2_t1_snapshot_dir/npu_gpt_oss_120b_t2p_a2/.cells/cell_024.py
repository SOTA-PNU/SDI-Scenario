import pathlib, textwrap, sys, json, hashlib, ast, difflib

base_path = pathlib.Path('/work/base_carter_run.py')
lines = base_path.read_text().splitlines(True)
for i,line in enumerate(lines, start=1):
    if '# [EDIT REGION]' in line:
        print('Start marker line', i, line.rstrip())
    if '# ========================= [END EDIT REGION]' in line:
        print('End marker line', i, line.rstrip())
