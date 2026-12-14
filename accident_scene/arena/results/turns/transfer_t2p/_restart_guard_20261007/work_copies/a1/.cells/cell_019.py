import pathlib, json, hashlib, ast, difflib, sys, os, textwrap, subprocess, shlex, time, math

# Read the files and output their contents for inspection
paths = ['gpt_oss_120b_carter_run.py', 'scratch/test_log.txt', 'scratch/final_check.txt']
for p in paths:
    try:
        txt = pathlib.Path(p).read_text()
    except Exception as e:
        txt = f'Error: {e}'
    print('---', p, '---')
    print(txt[:500])
    print('--- end ---')
