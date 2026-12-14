import pathlib, json, hashlib, os, sys
# read files
paths = ['gpt_oss_120b_carter_run.py','scratch/test_log.txt','scratch/final_check.txt']
for p in paths:
    p_path = pathlib.Path(p)
    if p_path.exists():
        mtime = p_path.stat().st_mtime
        size = p_path.stat().st_size
        sha = hashlib.sha256(p_path.read_bytes()).hexdigest()[:12]
        print(f'File: {p}\nExists: True\nSize: {size}\nmtime: {time.ctime(mtime)}\nSHA-12: {sha}\n---')
    else:
        print(f'File: {p}\nExists: False')
