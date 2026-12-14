import pathlib, json, hashlib, os, time
files = ['gpt_oss_120b_carter_run.py', 'scratch/test_log.txt', 'scratch/final_check.txt']
for f in files:
    p = pathlib.Path(f)
    if p.exists():
        data = p.read_bytes()
        sha = hashlib.sha256(data).hexdigest()[:12]
        size = p.stat().st_size
        mtime = p.stat().st_mtime
        print(f'File: {f}\nExists: True\nSize: {size}\nmtime: {time.ctime(mtime)}\nSHA-12: {sha}\n---')
    else:
        print(f'File: {f}\nExists: False\n---')
