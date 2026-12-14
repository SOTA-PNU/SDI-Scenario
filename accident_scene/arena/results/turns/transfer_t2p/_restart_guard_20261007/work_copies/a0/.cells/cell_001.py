# PURPOSE = 'Create scratch directory and head.py'
import os, pathlib, json, time, sys
scratch = pathlib.Path('/work/scratch')
scratch.mkdir(exist_ok=True)
head_path = scratch / 'head.py'
head_content = '''import sys, json, time, pathlib
sys.stdout.reconfigure(line_buffering=True)
if '/work/scratch' not in sys.path:
    sys.path.insert(0, '/work/scratch')
_p = pathlib.Path('/work/scratch/budget.json')
_b = json.loads(_p.read_text()) if _p.exists() else {'answer': 0}
if globals().get('NEW_ANSWER') or _b['answer'] == 0:
    _b = {'answer': _b['answer'] + 1, 'cell': 0, 't0': time.time()}
_b['cell'] += 1
_p.write_text(json.dumps(_b))
print(f"[답 {_b['answer']} · 셀 {_b['cell']}/28 · 첫 셀부터 {(time.time() - _b['t0']) / 60:.0f}분] 목적: {globals().get('PURPOSE', '?')}")
''' 
head_path.write_text(head_content)
print('Created scratch/head.py')
# summary
print('요약: 만든 scratch 디렉터리와 head.py')