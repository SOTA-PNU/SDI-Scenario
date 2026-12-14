import pathlib, hashlib, json, os, sys
candidate_path = pathlib.Path('/work/gpt_oss_120b_carter_run.py')
sha = hashlib.sha256(candidate_path.read_bytes()).hexdigest()[:12]
print('SHA256 prefix:', sha)
print('mtime:', candidate_path.stat().st_mtime)
