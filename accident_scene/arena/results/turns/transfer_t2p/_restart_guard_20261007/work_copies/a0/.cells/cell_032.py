import pathlib, hashlib, os, time

files = {
    'test_log': pathlib.Path('/work/scratch/test_log.txt'),
    'final_check': pathlib.Path('/work/scratch/final_check.txt'),
    'candidate': pathlib.Path('/work/gpt_oss_120b_carter_run.py')
}
for name, p in files.items():
    print(name, 'exists?', p.exists())
    if p.exists():
        mtime = p.stat().st_mtime
        print('  mtime:', time.strftime('%Y-%m-%d %H:%M:%S', time.localtime(mtime)))
        # compute sha256
        if name == 'candidate':
            data = p.read_bytes()
            sha = hashlib.sha256(data).hexdigest()[:12]
            print('  sha256 prefix:', sha)
