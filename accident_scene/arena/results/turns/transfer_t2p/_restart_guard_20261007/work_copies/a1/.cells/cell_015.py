import os, json, time, pathlib
files = ['gpt_oss_120b_carter_run.py', 'scratch/test_log.txt', 'scratch/final_check.txt']
for f in files:
    p = pathlib.Path(f)
    print(f'File: {f}')
    print('Exists:', p.exists())
    if p.exists():
        print('Size:', p.stat().st_size)
        print('mtime:', time.ctime(p.stat().st_mtime))
    print('---')