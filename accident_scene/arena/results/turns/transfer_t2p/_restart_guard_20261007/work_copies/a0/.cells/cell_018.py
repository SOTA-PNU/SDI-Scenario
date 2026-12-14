import os, pathlib, time
files = ['scratch/test_log.txt', 'scratch/final_check.txt', 'gpt_oss_120b_carter_run.py']
for f in files:
    p = pathlib.Path(f)
    if p.exists():
        ts = p.stat().st_mtime
        print(f'{f}: exists, mtime={time.ctime(ts)}')
    else:
        print(f'{f}: does NOT exist')
