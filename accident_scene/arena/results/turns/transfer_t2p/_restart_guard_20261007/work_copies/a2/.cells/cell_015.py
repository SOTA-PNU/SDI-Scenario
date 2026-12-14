import os, pathlib, datetime
files = {
    'test_log': pathlib.Path('/work/scratch/test_log.txt'),
    'final_check': pathlib.Path('/work/scratch/final_check.txt'),
    'candidate': pathlib.Path('/work/gpt_oss_120b_carter_run.py')
}
for name, p in files.items():
    if p.exists():
        mtime = datetime.datetime.fromtimestamp(p.stat().st_mtime).isoformat()
        size = p.stat().st_size
        print(f"{name}: exists, mtime={mtime}, size={size}")
    else:
        print(f"{name}: NOT FOUND")
