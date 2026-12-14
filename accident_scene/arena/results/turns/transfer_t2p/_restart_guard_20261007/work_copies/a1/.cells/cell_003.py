import os, pathlib, json, hashlib, time
base = pathlib.Path('/work')
for p in ['scratch/test_log.txt','scratch/final_check.txt','gpt_oss_120b_carter_run.py']:
    fp = base / p
    if fp.exists():
        stat = fp.stat()
        mtime = time.strftime('%Y-%m-%d %H:%M:%S', time.localtime(stat.st_mtime))
        sha = hashlib.sha256(fp.read_bytes()).hexdigest()[:12]
        size = stat.st_size
        print(p, 'exists', True, 'size', size, 'mtime', mtime, 'sha12', sha)
    else:
        print(p, 'exists', False)
