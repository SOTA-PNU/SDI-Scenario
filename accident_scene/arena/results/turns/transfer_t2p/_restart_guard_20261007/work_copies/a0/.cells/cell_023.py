import pathlib, os, hashlib, ast, sys, time

candidate_path = pathlib.Path('/work/gpt_oss_120b_carter_run.py')
print('Candidate exists?', candidate_path.exists())
print('Size', candidate_path.stat().st_size if candidate_path.exists() else None)
print('First 200 chars')
if candidate_path.exists():
    print(candidate_path.read_text()[:200])
