import pathlib, json, datetime
for p in ['/work/scratch/test_log.txt','/work/scratch/final_check.txt','/work/gpt_oss_120b_carter_run.py']:
    path=pathlib.Path(p)
    if path.exists():
        print(p, 'exists, mtime:', datetime.datetime.fromtimestamp(path.stat().st_mtime).isoformat())
        print('size:', path.stat().st_size)
        if path.suffix=='.txt':
            print('first 200 chars:')
            print(path.read_text()[:200])
        else:
            print('first 200 chars of code:')
            print(path.read_text()[:200])
    else:
        print(p, 'does NOT exist')
