import pathlib, hashlib, sys, textwrap
path = pathlib.Path('/work/gpt_oss_120b_carter_run.py')
print('Candidate file exists?', path.exists())
print('Size:', path.stat().st_size)
print('First 200 chars:')
print(path.read_text(encoding='utf-8')[:200])
print('Last 200 chars:')
print(path.read_text(encoding='utf-8')[-200:])