import pathlib, os, sys, hashlib, ast, textwrap, json, time
from pathlib import Path
candidate_path = Path('/work/gpt_oss_120b_carter_run.py')
print('candidate size', candidate_path.stat().st_size)
content = candidate_path.read_text()
print('--- start of candidate file ---')
print(content[:2000])
print('--- end of candidate file ---')
