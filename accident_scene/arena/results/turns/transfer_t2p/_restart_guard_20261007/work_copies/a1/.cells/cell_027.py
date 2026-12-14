import pathlib, sys, json, time, hashlib, ast, textwrap, os

# Print candidate content
p = pathlib.Path('/work/gpt_oss_120b_carter_run.py')
print(p.read_text()[:500])