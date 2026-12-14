import pathlib, hashlib, json, sys, os
p = pathlib.Path('gpt_oss_120b_carter_run.py')
print(p.read_text()[:1000])