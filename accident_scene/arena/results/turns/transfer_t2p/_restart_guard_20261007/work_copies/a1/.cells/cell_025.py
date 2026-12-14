import pathlib, json, sys, os, hashlib, ast, difflib, textwrap
p = pathlib.Path('/work/scratch/assemble.py')
print('Exists?', p.exists())
if p.exists():
    print(p.read_text()[:500])
