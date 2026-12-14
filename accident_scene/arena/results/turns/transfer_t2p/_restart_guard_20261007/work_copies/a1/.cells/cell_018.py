import os, pathlib, time, json
files = ['gpt_oss_120b_carter_run.py', 'scratch/test_log.txt', 'scratch/final_check.txt']
for f in files:
    p = pathlib.Path(f)
    if p.exists():
        stat = p.stat()
        print(f"{f}: mtime={time.ctime(stat.st_mtime)} size={stat.st_size}")
    else:
        print(f"{f}: does not exist")