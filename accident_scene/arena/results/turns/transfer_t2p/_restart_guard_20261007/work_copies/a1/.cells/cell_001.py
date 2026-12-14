import os, pathlib, hashlib, sys

base_path = pathlib.Path('/work/base_carter_run.py')
print('Exists?', base_path.exists())
print('Size', base_path.stat().st_size)
print('Lines', sum(1 for _ in open(base_path, 'r', encoding='utf-8')))
content = base_path.read_bytes()
sha = hashlib.sha256(content).hexdigest()
print('SHA256', sha)
print('First 12', sha[:12])
print('Python version', sys.version)
import numpy
print('NumPy version', numpy.__version__)
