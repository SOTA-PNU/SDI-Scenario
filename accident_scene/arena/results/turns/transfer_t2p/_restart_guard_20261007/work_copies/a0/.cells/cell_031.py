import pathlib, sys, hashlib, ast, os, time, subprocess, textwrap, json
import pathlib, os, sys, hashlib, ast, subprocess, time
path = pathlib.Path('/work/gpt_oss_120b_carter_run.py')
print('candidate file size:', path.stat().st_size)
print('first 300 chars:')
print(path.read_text()[:300])
print('...')
print('snippet around edit region:')
content = path.read_text()
start = content.find('# [EDIT REGION]')
print(content[start-200:start+200])
