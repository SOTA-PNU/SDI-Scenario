import pathlib, sys, json, hashlib, ast, re, os
p = pathlib.Path('/work/scratch/assemble.py')
print('Exists?', p.exists())
if p.exists():
    print('Size', p.stat().st_size)
    print('First 200 chars:')
    print(p.read_text()[:200])
