import pathlib, textwrap, json, sys, os
path = pathlib.Path('/work/base_carter_run.py')
print('File size:', path.stat().st_size)
print('First 200 chars:')
print(path.read_text(encoding='utf-8')[:200])
print('---')
print('Last 200 chars:')
print(path.read_text(encoding='utf-8')[-200:])