import pathlib, sys, textwrap, json, os

candidate_path = pathlib.Path('/work/gpt_oss_120b_carter_run.py')
print('Candidate exists?', candidate_path.exists())
print('Size', candidate_path.stat().st_size)
print('First 500 chars:')
print(candidate_path.read_text()[:500])
