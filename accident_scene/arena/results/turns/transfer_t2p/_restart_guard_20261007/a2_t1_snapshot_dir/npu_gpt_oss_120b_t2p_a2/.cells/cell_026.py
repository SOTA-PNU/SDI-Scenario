import pathlib, sys, re, hashlib, json, textwrap, os

BASE_PATH = pathlib.Path('/work/base_carter_run.py')
print('Reading base file...')
text = BASE_PATH.read_text(encoding='utf-8')
print('File length:', len(text))
print('First 200 chars:', text[:200])
print('Last 200 chars:', text[-200:])
print('Markers:')
for i,line in enumerate(text.splitlines()):
    if '# [EDIT REGION]' in line or '# ========================= [END EDIT REGION]' in line:
        print(i+1, line)
