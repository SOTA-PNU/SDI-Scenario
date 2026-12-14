import pathlib, json, hashlib, sys, os
p = pathlib.Path('/work/base_carter_run.py')
print('Exists?', p.exists())
print('Size', p.stat().st_size)
print('First 500 chars:')
print(p.read_text()[:500])